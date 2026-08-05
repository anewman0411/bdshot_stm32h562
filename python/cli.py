import time

from serial_comm import SerialComm
from config import Config

def print_one_line_telemetry(motor_data):
    print("----------------------------------------------------------------------------------")
    print("                                one-line TELEMETRY")
    print("    RPM   |  eRPM  |  Temperature C |  Voltage V |  Current A |  Stress |  status |")
    for i in range(4):
        md = motor_data[i]
        print(f"M{i+1}: {md['RPM']:5} | {md['eRPM']:6} | {md['Temperature']:14} | {md['Voltage']:10} | {md['Current']:10} | {md['Stress']:7} | {md['Status']:7} |")

def print_kiss_telemetry(kiss_data):
    print("\n----------------------------------------------------------------------------------")
    print("                                KISS TELEMETRY")
    print(" Temperature C |  Voltage V |  Current A  |  Consumption mAh  |")
    print(f"        {kiss_data['Temperature']:.0f}      |        {kiss_data['Voltage']:.1f} |         {kiss_data['Current']:.1f} |               {kiss_data['Consumption']:.0f} |     ")
    print("------------------------------------------------------------------------------------")

def run_cli(config: Config):
    ser = SerialComm(config.serial_port, config.baud_rate)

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

    # Send disarm for 5 seconds (at ~10Hz)
    print(f"Sending disarm ({config.disarm_value}) for 5 seconds...")
    start_time = time.time()
    while time.time() - start_time < 5:
        ser.send_motors(config.disarm_value, config.disarm_value, config.disarm_value, config.disarm_value)
        ser.recv_feedback()
        time.sleep(0.1)

    # Then send 120 repeatedly
    print("Now sending 120 repeatedly...")
    try:
        while True:
            ser.send_motors(120, 120, 120, 120)
            feedback = ser.recv_feedback()
            if feedback[0]:
                motors, kiss, edt = feedback
                if kiss:
                    ktemp, kvolt, kcurr, kcons = kiss
                    kiss_data["Temperature"] = ktemp
                    kiss_data["Voltage"] = kvolt
                    kiss_data["Current"] = kcurr
                    kiss_data["Consumption"] = kcons

                # Latched per-motor EDT fields, present in every packet.
                if edt:
                    for i, fields in enumerate(edt):
                        motor_data[i].update(fields)

                for i, fm in enumerate(motors):
                    result = SerialComm.parse_telemetry(fm, config.poles)
                    if result[0] == "eRPM":
                        motor_data[i]["eRPM"] = result[1]
                        motor_data[i]["RPM"] = result[2]
                    else:
                        motor_data[i][result[0]] = result[1]

                print_one_line_telemetry(motor_data)
                print_kiss_telemetry(kiss_data)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("Disarming before exit...")
        for _ in range(5):
            ser.send_motors(config.disarm_value, config.disarm_value, config.disarm_value, config.disarm_value)
            time.sleep(0.1)
        ser.close()