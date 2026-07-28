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

    def recv_feedback(self):
        buffer = bytearray()
        while True:
            byte = self.ser.read(1)
            if not byte:
                return None, None  # Timeout
            buffer.append(byte[0])
            if len(buffer) >= 27 and buffer[0] == 0xAA:
                computed_crc = self.crc16(buffer[:25])
                received_crc = struct.unpack('<H', buffer[25:27])[0]
                if computed_crc == received_crc:
                    # Valid long packet
                    fm1, fm2, fm3, fm4 = struct.unpack('<HHHH', buffer[1:9])
                    ktemp, kvolt, kcurr, kcons = struct.unpack('<ffff', buffer[9:25])
                    kiss = (ktemp, kvolt, kcurr, kcons)
                    return (fm1, fm2, fm3, fm4), kiss
            if len(buffer) >= 11 and buffer[0] == 0xAA:
                computed_crc = self.crc16(buffer[:9])
                received_crc = struct.unpack('<H', buffer[9:11])[0]
                if computed_crc == received_crc:
                    # Valid short packet
                    fm1, fm2, fm3, fm4 = struct.unpack('<HHHH', buffer[1:9])
                    return (fm1, fm2, fm3, fm4), None
            if len(buffer) > 27:
                # Too long without sync: shift buffer by 1
                buffer = buffer[1:]

    def close(self):
        self.ser.close()