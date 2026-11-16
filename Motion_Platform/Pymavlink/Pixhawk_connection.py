
import serial
import time

from pymavlink.dialects.v20 import ardupilotmega as mavlink

# ==========================================
# CONFIGURATION
# ==========================================

PORT = "COM11"
BAUD = 115200

PIXHAWK_SYSID = 1

ARDUINO_SYSID = 42
ARDUINO_COMPID = 191

PYTHON_SYSID = 255
PYTHON_COMPID = 190

STATUS_COMMAND = 31012

# ==========================================
# OPEN SERIAL CONNECTION
# ==========================================

print("Connecting to Pixhawk...")

ser = serial.Serial(
    PORT,
    BAUD,
    timeout=0.05,
    write_timeout=2
)

time.sleep(1)

# One MAVLink object for sending and receiving
master = mavlink.MAVLink(ser)

master.srcSystem = PYTHON_SYSID
master.srcComponent = PYTHON_COMPID
master.robust_parsing = True

# ==========================================
# RECEIVE HELPER
# ==========================================

def receive_messages(duration):

    start = time.time()
    received_messages = []

    while time.time() - start < duration:

        data = ser.read(128)

        if not data:
            continue

        for byte in data:

            msg = master.parse_char(bytes([byte]))

            if msg is None:
                continue

            if msg.get_type() == "BAD_DATA":
                continue

            received_messages.append(msg)

    return received_messages


# ==========================================
# WAIT FOR PIXHAWK HEARTBEAT
# ==========================================

print("Waiting for Pixhawk heartbeat...")

pixhawk_connected = False
start = time.time()

while time.time() - start < 15:

    messages = receive_messages(0.5)

    for msg in messages:

        if (msg.get_type() == "HEARTBEAT"
                and msg.get_srcSystem() == PIXHAWK_SYSID):

            print("\nPIXHAWK CONNECTION SUCCESSFUL")
            print("System ID    :", msg.get_srcSystem())
            print("Component ID :", msg.get_srcComponent())

            pixhawk_connected = True
            break

    if pixhawk_connected:
        break

if not pixhawk_connected:

    print("ERROR: Pixhawk heartbeat not received.")

    ser.close()
    raise SystemExit


# ==========================================
# CHECK ARDUINO HEARTBEAT
# ==========================================

print("\nChecking Arduino heartbeat for 5 seconds...")

arduino_heartbeat = False

messages = receive_messages(5)

for msg in messages:

    if msg.get_type() == "HEARTBEAT":

        print(
            "HEARTBEAT:",
            "SYSID =", msg.get_srcSystem(),
            "COMPID =", msg.get_srcComponent()
        )

        if (msg.get_srcSystem() == ARDUINO_SYSID
                and msg.get_srcComponent() == ARDUINO_COMPID):

            arduino_heartbeat = True

if arduino_heartbeat:
    print("\nARDUINO HEARTBEAT RECEIVED!")
else:
    print("\nArduino heartbeat not visible on PC yet.")


# ==========================================
# SEND STATUS COMMAND
# ==========================================

print("\nSending STATUS command to Arduino...")

master.command_long_send(
    ARDUINO_SYSID,
    ARDUINO_COMPID,
    STATUS_COMMAND,
    0,
    0, 0, 0, 0, 0, 0, 0
)

ser.flush()

print("STATUS command transmitted.")
print("Waiting for Arduino response...\n")


# ==========================================
# RECEIVE ARDUINO RESPONSE
# ==========================================

start = time.time()

ack_received = False
status_received = False

while time.time() - start < 15:

    messages = receive_messages(1)

    for msg in messages:

        msg_type = msg.get_type()
        sysid = msg.get_srcSystem()
        compid = msg.get_srcComponent()

        if msg_type == "HEARTBEAT":

            if sysid == ARDUINO_SYSID:

                print(
                    "ARDUINO HEARTBEAT:",
                    "SYSID =", sysid,
                    "COMPID =", compid
                )

                arduino_heartbeat = True

        if sysid != ARDUINO_SYSID:
            continue

        print("\nARDUINO MESSAGE RECEIVED")
        print("Message Type :", msg_type)
        print("SYSID        :", sysid)
        print("COMPID       :", compid)

        if msg_type == "COMMAND_ACK":

            print("Command ID   :", msg.command)
            print("Result       :", msg.result)

            if msg.command == STATUS_COMMAND:
                ack_received = True

        elif msg_type == "STATUSTEXT":

            print("Status       :", msg.text)

            status_received = True

        print("------------------------------------")


# ==========================================
# FINAL RESULT
# ==========================================

print("\n========== FINAL RESULT ==========")

print("Pixhawk connection :", "SUCCESS")
print("Arduino heartbeat  :", "SUCCESS" if arduino_heartbeat else "NOT RECEIVED")
print("Arduino ACK        :", "SUCCESS" if ack_received else "NOT RECEIVED")
print("Arduino STATUSTEXT :", "SUCCESS" if status_received else "NOT RECEIVED")

if ack_received and status_received:
    print("\nTWO-WAY MAVLINK COMMUNICATION VERIFIED.")
else:
    print("\nCOMMUNICATION TEST INCOMPLETE.")

ser.close()

print("\nTest completed.")
