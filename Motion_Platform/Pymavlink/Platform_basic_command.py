
import serial
import time

from pymavlink.dialects.v20 import ardupilotmega as mavlink

# --------------------------------------------------
# Configuration
# --------------------------------------------------

PIXHAWK_PORT = "COM11"
PIXHAWK_BAUD = 115200

ARDUINO_SYSID = 42
ARDUINO_COMPID = 191

PLATFORM_COMMAND = 31010

# --------------------------------------------------
# Connect to Pixhawk
# --------------------------------------------------

ser = serial.Serial(
    PIXHAWK_PORT,
    PIXHAWK_BAUD,
    timeout=0.1,
    write_timeout=2
)

master = mavlink.MAVLink(ser)
master.srcSystem = 255
master.srcComponent = 190
master.robust_parsing = True

print("\nConnected to Pixhawk:", PIXHAWK_PORT)
print("Python SYSID: 255")
print("Python COMPID: 190")

# --------------------------------------------------
# Receive MAVLink messages
# --------------------------------------------------

def receive_messages(duration):
    start_time = time.time()

    while time.time() - start_time < duration:

        data = ser.read(256)

        for byte in data:

            msg = master.parse_char(bytes([byte]))

            if msg is None:
                continue

            msg_type = msg.get_type()

            if msg_type == "BAD_DATA":
                continue

            source_system = msg.get_srcSystem()
            source_component = msg.get_srcComponent()

            if msg_type == "HEARTBEAT":

                if (source_system == ARDUINO_SYSID and
                    source_component == ARDUINO_COMPID):

                    print("\nArduino heartbeat received.")

            elif msg_type == "COMMAND_ACK":

                if msg.command == PLATFORM_COMMAND:
                    print("\nCOMMAND_ACK received from Arduino")
                    print("Command:", msg.command)
                    print("Result:", msg.result)

                    if msg.result == mavlink.MAV_RESULT_ACCEPTED:
                        print("Arduino accepted the command.")
                    else:
                        print("Command was not accepted.")

            elif msg_type == "STATUSTEXT":

                print(
                    "\nSTATUSTEXT from SYSID",
                    source_system,
                    ":",
                    msg.text
                )

# --------------------------------------------------
# Send pitch, roll and height
# --------------------------------------------------

def send_platform_command(pitch, roll, height):

    print("\n--------------------------------")
    print("Sending PLATFORM_COMMAND")
    print("--------------------------------")

    print("Pitch :", pitch, "degrees")
    print("Roll  :", roll, "degrees")
    print("Height:", height, "cm")

    master.command_long_send(
        ARDUINO_SYSID,
        ARDUINO_COMPID,
        PLATFORM_COMMAND,
        0,          # confirmation
        float(pitch),
        float(roll),
        float(height),
        0,
        0,
        0,
        0
    )

    print("Command transmitted.")

    # Allow time for Arduino to receive and acknowledge
    receive_messages(2)


# --------------------------------------------------
# Main test sequence
# --------------------------------------------------

try:

    print("\nListening for Arduino heartbeat...")
    receive_messages(5)

    test_commands = [
        (0.0,  0.0, 49.0),
        (2.0,  0.0, 49.0),
        (0.0,  2.0, 49.0),
        (-2.0, -2.0, 47.0)
    ]

    for pitch, roll, height in test_commands:

        send_platform_command(
            pitch,
            roll,
            height
        )

        time.sleep(1)

    print("\n================================")
    print("ALL TEST COMMANDS TRANSMITTED")
    print("================================")

except KeyboardInterrupt:

    print("\nTest interrupted by user.")

finally:

    ser.close()
    print("Pixhawk serial connection closed.")
