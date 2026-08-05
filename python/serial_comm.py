import serial
import serial.tools.list_ports
import time
import struct

# USB VID:PID the bdshot board enumerates as (see USB_DEVICE/App/usbd_desc.c).
# Distinct from the stm32_template board's PID so both can be plugged in and
# told apart.
BDSHOT_USB_VID = 0x0483
BDSHOT_USB_PID = 0x5741


def find_bdshot_port():
    """Return the device path of a plugged-in bdshot board, or None."""
    for port in serial.tools.list_ports.comports():
        if port.vid == BDSHOT_USB_VID and port.pid == BDSHOT_USB_PID:
            return port.device
    return None


class SerialComm:
    @staticmethod
    def crc16(data: bytes) -> int:
        crc = 0xFFFF
        for byte in data:
            crc ^= byte << 8
            for _ in range(8):
                crc = (crc << 1) ^ 0x1021 if crc & 0x8000 else (crc << 1)
        return crc & 0xFFFF

    @staticmethod
    def parse_telemetry(tele, poles):
        value = tele
        prefix = (value >> 8) & 0xF
        if (prefix & 0x1) == 0:  # EDT if MSB == 0
            edt_value = value & 0xFF  # 0-255 range
            if prefix == 0x2:
                return "Temperature", edt_value
            elif prefix == 0x4:
                return "Voltage", edt_value * 0.25
            elif prefix == 0x6:
                return "Current", edt_value
            elif prefix == 0x8:
                return "Debug1", edt_value
            elif prefix == 0xA:
                return "Debug2", edt_value
            elif prefix == 0xC:
                return "Stress", edt_value
            elif prefix == 0xE:
                return "Status", edt_value

        # eRPM
        exp = value >> 9
        mant = value & 0x1FF
        period = mant << exp
        if period == 0:
            erpm = 0
        else:
            erpm = 60 * 1000000 // period
        rpm = erpm * 2 // poles
        return "eRPM", erpm, rpm

    def __init__(self, port, baud, timeout=0.01):
        try:
            self.ser = serial.Serial(port, baud, timeout=timeout)
        except serial.SerialException as e:
            fallback = find_bdshot_port()
            if fallback is None or fallback == port:
                raise RuntimeError(f"Failed to open serial port {port}: {e}")
            self.ser = serial.Serial(fallback, baud, timeout=timeout)

    def send_motors(self, m1, m2, m3, m4):
        m1 = max(0, min(2047, m1))
        m2 = max(0, min(2047, m2))
        m3 = max(0, min(2047, m3))
        m4 = max(0, min(2047, m4))

        data = struct.pack('<BHHHH', 0xAA, m1, m2, m3, m4)
        crc = self.crc16(data)
        packet = data + struct.pack('<H', crc)
        self.ser.write(packet)

    # Wire format - see the header comment in src/serial.c.
    #   short: 0xAA | tele1..4 (u16 LE) | EDT block (20 B) | crc16   = 31 B
    #   long : short + temp,volt,curr,cons (f32 LE) | crc16          = 47 B
    SHORT_LEN = 31
    LONG_LEN = 47
    EDT_OFF = 9          # EDT block starts right after the four tele words
    EDT_LEN = 20         # 5 bytes x 4 motors

    @staticmethod
    def parse_edt(block):
        """Decode the per-motor EDT block into a list of dicts, motors 1..4.

        These are values the firmware latched from extended DShot frames. They
        arrive far more rarely than eRPM frames, which is exactly why the board
        latches them and sends the latest every packet rather than making the
        host catch one live.
        """
        motors = []
        for i in range(4):
            temp, volt, curr, stress, status = block[i * 5:(i + 1) * 5]
            motors.append({
                "Temperature": temp,
                "Voltage": volt * 0.25,   # EDT carries voltage in 0.25V steps
                "Current": curr,
                "Stress": stress,
                "Status": status,
            })
        return motors

    def recv_feedback(self):
        """Return ((tele1..4), kiss_or_None, edt_or_None), or (None, None, None).

        Longest form is tested first so a long packet is never mis-read as a
        short one that happens to be followed by float bytes.
        """
        buffer = bytearray()
        while True:
            byte = self.ser.read(1)
            if not byte:
                return None, None, None  # Timeout
            buffer.append(byte[0])

            if len(buffer) >= self.LONG_LEN and buffer[0] == 0xAA:
                body = self.LONG_LEN - 2
                if self.crc16(buffer[:body]) == struct.unpack(
                        '<H', buffer[body:self.LONG_LEN])[0]:
                    tele = struct.unpack('<HHHH', buffer[1:9])
                    edt = self.parse_edt(buffer[self.EDT_OFF:self.EDT_OFF + self.EDT_LEN])
                    kiss = struct.unpack('<ffff', buffer[29:45])
                    return tele, kiss, edt

            if len(buffer) >= self.SHORT_LEN and buffer[0] == 0xAA:
                body = self.SHORT_LEN - 2
                if self.crc16(buffer[:body]) == struct.unpack(
                        '<H', buffer[body:self.SHORT_LEN])[0]:
                    tele = struct.unpack('<HHHH', buffer[1:9])
                    edt = self.parse_edt(buffer[self.EDT_OFF:self.EDT_OFF + self.EDT_LEN])
                    return tele, None, edt

            if len(buffer) > self.LONG_LEN:
                # Slide the window: resync on the next plausible sync byte.
                buffer = buffer[1:]

    def close(self):
        self.ser.close()