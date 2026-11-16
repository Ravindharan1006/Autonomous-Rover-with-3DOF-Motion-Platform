
#include "MAVLink_ardupilotmega.h"

// Arduino identity
#define ARDUINO_SYSID  42
#define ARDUINO_COMPID 191

// Custom command IDs
#define PLATFORM_COMMAND 31010

// MAVLink parser
mavlink_message_t incomingMessage;
mavlink_status_t mavStatus;

// Timing
unsigned long lastHeartbeatTime = 0;
const unsigned long HEARTBEAT_INTERVAL_MS = 1000;

// --------------------------------------------------
// Send a MAVLink message through Pixhawk TELEM2
// --------------------------------------------------
void sendMavlinkMessage(mavlink_message_t *msg)
{
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];

    uint16_t length = mavlink_msg_to_send_buffer(buffer, msg);

    Serial1.write(buffer, length);
}

// --------------------------------------------------
// Send Arduino heartbeat
// --------------------------------------------------
void sendHeartbeat()
{
    mavlink_message_t msg;

    mavlink_msg_heartbeat_pack(
        ARDUINO_SYSID,
        ARDUINO_COMPID,
        &msg,
        MAV_TYPE_ONBOARD_CONTROLLER,
        MAV_AUTOPILOT_INVALID,
        0,
        0,
        MAV_STATE_STANDBY
    );

    sendMavlinkMessage(&msg);
}

// --------------------------------------------------
// Send COMMAND_ACK to the original command sender
// --------------------------------------------------
void sendCommandAck(
    uint16_t command,
    uint8_t result,
    uint8_t targetSystem,
    uint8_t targetComponent)
{
    mavlink_message_t msg;

    mavlink_msg_command_ack_pack(
        ARDUINO_SYSID,
        ARDUINO_COMPID,
        &msg,
        command,
        result,
        0,                  // progress
        0,                  // result_param2
        targetSystem,
        targetComponent
    );

    sendMavlinkMessage(&msg);
}

// --------------------------------------------------
// Process received COMMAND_LONG messages
// --------------------------------------------------
void processCommand(mavlink_message_t *msg)
{
    mavlink_command_long_t command;

    mavlink_msg_command_long_decode(msg, &command);

    // Accept only commands addressed to this Arduino
    if (command.target_system != ARDUINO_SYSID ||
        command.target_component != ARDUINO_COMPID)
    {
        return;
    }

    if (command.command == PLATFORM_COMMAND)
    {
        float pitch  = command.param1;
        float roll   = command.param2;
        float height = command.param3;

        Serial.println();
        Serial.println("================================");
        Serial.println("PLATFORM COMMAND RECEIVED");
        Serial.println("================================");

        Serial.print("Pitch  (param1): ");
        Serial.print(pitch, 3);
        Serial.println(" degrees");

        Serial.print("Roll   (param2): ");
        Serial.print(roll, 3);
        Serial.println(" degrees");

        Serial.print("Height (param3): ");
        Serial.print(height, 3);
        Serial.println(" cm");

        Serial.println("================================");

        // Acknowledge the command sender
        sendCommandAck(
            PLATFORM_COMMAND,
            MAV_RESULT_ACCEPTED,
            msg->sysid,
            msg->compid
        );

        Serial.println("COMMAND_ACK sent to Python.");
    }
}

// --------------------------------------------------
// Read and parse incoming MAVLink bytes from Pixhawk
// --------------------------------------------------
void handleMavlink()
{
    while (Serial1.available() > 0)
    {
        uint8_t incomingByte = Serial1.read();

        if (mavlink_parse_char(
                MAVLINK_COMM_0,
                incomingByte,
                &incomingMessage,
                &mavStatus))
        {
            if (incomingMessage.msgid == MAVLINK_MSG_ID_COMMAND_LONG)
            {
                processCommand(&incomingMessage);
            }
        }
    }
}

// --------------------------------------------------
// Setup
// --------------------------------------------------
void setup()
{
    Serial.begin(115200);
    Serial1.begin(57600);

    delay(1500);

    Serial.println();
    Serial.println("Arduino UNO R4 MAVLink Test");
    Serial.println("UART: Serial1, 57600 baud");
    Serial.println("Arduino SYSID: 42");
    Serial.println("Arduino COMPID: 191");
    Serial.println("Waiting for PLATFORM_COMMAND...");
}

// --------------------------------------------------
// Main loop
// --------------------------------------------------
void loop()
{
    handleMavlink();

    if (millis() - lastHeartbeatTime >= HEARTBEAT_INTERVAL_MS)
    {
        lastHeartbeatTime = millis();
        sendHeartbeat();
    }
}
