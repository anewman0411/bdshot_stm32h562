# Updated: Bdshot_v3_four_rpm_feedbacks_working/dshot_serial.py
import serial
import time
import struct
import binascii  # For CRC

# CRC16-CCITT implementation
def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = (crc << 1) ^ 0x1021 if crc & 0x8000 else (crc << 1)
    return crc & 0xFFFF

# Board talks USB CDC directly now (e.g. '/dev/ttyACM0' on Linux, 'COM3' on Windows).
ser = serial.Serial('/dev/ttyACM0', 921600, timeout=0.1)  # Reduced timeout for faster response

def send_motors(m1, m2, m3, m4):
    # Pack as little-endian: B for uint8, H for uint16 (sync + 4 motors)
    data = struct.pack('<BHHHH', 0xAA, m1, m2, m3, m4)
    crc = crc16(data)  # CRC over the 9 bytes (sync + data)
    packet = data + struct.pack('<H', crc)  # Append CRC
    ser.write(packet)

MOTOR_POLES_NUMBER = 14

def parse_telemetry(tele):
    value = tele
    prefix = (value >> 8) & 0xF
    if (prefix & 0x1) == 0:  # EDT if m MSB == 0
        edt_value = value & 0xFF  # Changed to 0xFF for 0-255 range per doc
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
    rpm = erpm * 2 // MOTOR_POLES_NUMBER
    return "eRPM", erpm, rpm

motor_data = [
    {
        "RPM": 0,
        "eRPM": 0,
        "Temperature": 0,
        "Voltage": 0.0,
        "Current": 0,
        "Stress": 0,
        "Status": 0
    } for _ in range(4)
]

kiss_data = {
    "Temperature": 0.0,
    "Voltage": 0.0,
    "Current": 0.0,
    "Consumption": 0.0
}

def print_one_line_telemetry():
    print("----------------------------------------------------------------------------------")
    print("                                one-line TELEMETRY")
    print("    RPM   |  eRPM  |  Temperature C |  Voltage V |  Current A |  Stress |  status |")
    for i in range(4):
        md = motor_data[i]
        print(f"M{i+1}: {md['RPM']:5} | {md['eRPM']:6} | {md['Temperature']:14} | {md['Voltage']:10} | {md['Current']:10} | {md['Stress']:7} | {md['Status']:7} |")

def print_kiss_telemetry():
    print("\n----------------------------------------------------------------------------------")
    print("                                KISS TELEMETRY")
    print(" Temperature C |  Voltage V |  Current A  |  Consumption mAh  |")
    print(f"        {kiss_data['Temperature']:.0f}      |        {kiss_data['Voltage']:.1f} |         {kiss_data['Current']:.1f} |               {kiss_data['Consumption']:.0f} |     ")
    print("------------------------------------------------------------------------------------")

def recv_feedback():
    # Read until we get a full valid packet (robust reading)
    buffer = bytearray()
    while True:
        byte = ser.read(1)
        if not byte:
            return None  # Timeout
        buffer.append(byte[0])
        if len(buffer) >= 27 and buffer[0] == 0xAA:
            # Check for long packet first (priority to longer if possible)
            computed_crc = crc16(buffer[:25])
            received_crc = struct.unpack('<H', buffer[25:27])[0]
            if computed_crc == received_crc:
                # Valid long packet
                fm1, fm2, fm3, fm4 = struct.unpack('<HHHH', buffer[1:9])
                ktemp, kvolt, kcurr, kcons = struct.unpack('<ffff', buffer[9:25])
                kiss_data["Temperature"] = ktemp
                kiss_data["Voltage"] = kvolt
                kiss_data["Current"] = kcurr
                kiss_data["Consumption"] = kcons
                for i, fm in enumerate([fm1, fm2, fm3, fm4]):
                    result = parse_telemetry(fm)
                    if result[0] == "eRPM":
                        motor_data[i]["eRPM"] = result[1]
                        motor_data[i]["RPM"] = result[2]
                    else:
                        motor_data[i][result[0]] = result[1]
                print_one_line_telemetry()
                print_kiss_telemetry()
                return (fm1, fm2, fm3, fm4)
        if len(buffer) >= 11 and buffer[0] == 0xAA:
            computed_crc = crc16(buffer[:9])
            received_crc = struct.unpack('<H', buffer[9:11])[0]
            if computed_crc == received_crc:
                # Valid short packet
                fm1, fm2, fm3, fm4 = struct.unpack('<HHHH', buffer[1:9])
                for i, fm in enumerate([fm1, fm2, fm3, fm4]):
                    result = parse_telemetry(fm)
                    if result[0] == "eRPM":
                        motor_data[i]["eRPM"] = result[1]
                        motor_data[i]["RPM"] = result[2]
                    else:
                        motor_data[i][result[0]] = result[1]
                print_one_line_telemetry()
                print_kiss_telemetry()
                return (fm1, fm2, fm3, fm4)
        if len(buffer) > 27:
            # Too long without sync: shift buffer by 1
            buffer = buffer[1:]

# Send 0 for 5 seconds (at ~10Hz)
print("Sending 0 for 5 seconds...")
start_time = time.time()
while time.time() - start_time < 5:
    send_motors(0, 0, 0, 0)
    recv_feedback()
    time.sleep(0.1)

# Then send 120 repeatedly
print("Now sending 120 repeatedly...")
while True:
    send_motors(120, 120, 120, 120)
    recv_feedback()
    time.sleep(0.1)

ser.close()