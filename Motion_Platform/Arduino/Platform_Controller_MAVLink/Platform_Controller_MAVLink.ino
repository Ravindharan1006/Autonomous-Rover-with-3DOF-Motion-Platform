#include <AccelStepper.h>
#include <MAVLink_ardupilotmega.h>
#include <math.h>

// ============================================================
//                     MAVLINK SETTINGS
// ============================================================

const uint8_t ARDUINO_SYSTEM_ID     = 42;
const uint8_t ARDUINO_COMPONENT_ID  = 191;

const uint8_t PIXHAWK_SYSTEM_ID     = 1;
const uint8_t PIXHAWK_COMPONENT_ID  = 1;

// Custom commands
const uint16_t PLATFORM_COMMAND = 31010;
const uint16_t HOME_COMMAND     = 31011;
const uint16_t STATUS_COMMAND   = 31012;
const uint16_t ESTOP_COMMAND    = 31013;


// ============================================================
//                     MOTOR PINS
// ============================================================

const uint8_t STEP_A = 9;
const uint8_t DIR_A  = 8;

const uint8_t STEP_B = 7;
const uint8_t DIR_B  = 6;

const uint8_t STEP_C = 5;
const uint8_t DIR_C  = 4;


// ============================================================
//                     STEPPERS
// ============================================================

AccelStepper motorA(
    AccelStepper::DRIVER,
    STEP_A,
    DIR_A
);

AccelStepper motorB(
    AccelStepper::DRIVER,
    STEP_B,
    DIR_B
);

AccelStepper motorC(
    AccelStepper::DRIVER,
    STEP_C,
    DIR_C
);


// ============================================================
//                     PLATFORM GEOMETRY
// ============================================================

const float SIDE_LENGTH = 50.0f;

const float M_DIST =
    (sqrt(3.0f) / 2.0f) * SIDE_LENGTH;

const float LEG_LENGTH = 49.0f;

const float MAX_SLIDE = 33.0f;

const float MIN_HEIGHT =
    sqrt(
        (LEG_LENGTH * LEG_LENGTH) -
        (MAX_SLIDE * MAX_SLIDE)
    );


// ============================================================
//                     MOTOR SETTINGS
// ============================================================

const float STEPS_PER_CM = 2000.0f;

const float MAX_SPEED = 4000.0f;

const float ACCELERATION = 2500.0f;


// ============================================================
//                     TIMEOUT
// ============================================================

const unsigned long MOTION_TIMEOUT = 30000UL;


// ============================================================
//                     MOTION STATES
// ============================================================

enum MotionState
{
    IDLE,
    MOVING,
    HOMING,
    ESTOPPED
};

MotionState motionState = IDLE;


// ============================================================
//                     CURRENT POSE
// ============================================================

float currentPitch  = 0.0f;
float currentRoll   = 0.0f;
float currentHeight = 49.0f;


// ============================================================
//                     TARGET POSE
// ============================================================

float targetPitch  = 0.0f;
float targetRoll   = 0.0f;
float targetHeight = 49.0f;


// ============================================================
//                     CURRENT SLIDES
// ============================================================

float currentSlideA = 0.0f;
float currentSlideB = 0.0f;
float currentSlideC = 0.0f;


// ============================================================
//                     TARGET SLIDES
// ============================================================

float targetSlideA = 0.0f;
float targetSlideB = 0.0f;
float targetSlideC = 0.0f;


// ============================================================
//                     MOTION TIMER
// ============================================================

unsigned long motionStartTime = 0;


// ============================================================
//                     MAVLINK
// ============================================================

mavlink_message_t mavlinkMsg;
mavlink_status_t mavlinkStatus;


// ============================================================
//                     FUNCTION DECLARATIONS
// ============================================================

void handleMavlink();

void runMotors();

void checkMotionComplete();

void calculateAndMove(
    float pitch,
    float roll,
    float height
);

void goHome(bool announce);

void emergencyStop(bool announce);

bool solvePose(
    float pitch,
    float roll,
    float height,
    float &slideA,
    float &slideB,
    float &slideC
);

void sendPlatformStatus(const char *text);

void sendCurrentStatus();

void sendCommandAck(
    uint16_t command,
    uint8_t result
);

const char* getMotionStateName();


// ============================================================
//                     SETUP
// ============================================================

void setup()
{
    Serial.begin(115200);

    delay(1000);

    Serial.println();
    Serial.println("======================================");
    Serial.println("       PLATFORM CONTROLLER");
    Serial.println("======================================");

    // Pixhawk TELEM2
    Serial1.begin(57600);

    // Motor configuration
    motorA.setMaxSpeed(MAX_SPEED);
    motorA.setAcceleration(ACCELERATION);

    motorB.setMaxSpeed(MAX_SPEED);
    motorB.setAcceleration(ACCELERATION);

    motorC.setMaxSpeed(MAX_SPEED);
    motorC.setAcceleration(ACCELERATION);

    // Software home position
    motorA.setCurrentPosition(0);
    motorB.setCurrentPosition(0);
    motorC.setCurrentPosition(0);

    motorA.moveTo(0);
    motorB.moveTo(0);
    motorC.moveTo(0);

    currentPitch  = 0.0f;
    currentRoll   = 0.0f;
    currentHeight = LEG_LENGTH;

    currentSlideA = 0.0f;
    currentSlideB = 0.0f;
    currentSlideC = 0.0f;

    targetPitch  = 0.0f;
    targetRoll   = 0.0f;
    targetHeight = LEG_LENGTH;

    targetSlideA = 0.0f;
    targetSlideB = 0.0f;
    targetSlideC = 0.0f;

    motionState = IDLE;

    Serial.println("USB baud     : 115200");
    Serial.println("TELEM2 baud  : 57600");
    Serial.println("SYSID        : 42");
    Serial.println("COMPID       : 191");
    Serial.println("Platform     : READY");

    sendPlatformStatus("ARDUINO READY");
}


// ============================================================
//                     MAIN LOOP
// ============================================================

void loop()
{
    // Must remain non-blocking
    runMotors();

    handleMavlink();

    checkMotionComplete();
}


// ============================================================
//                     MOTOR RUNNER
// ============================================================

void runMotors()
{
    motorA.run();
    motorB.run();
    motorC.run();
}


// ============================================================
//                     MAVLINK HANDLER
// ============================================================

void handleMavlink()
{
    while (Serial1.available())
    {
        uint8_t c = Serial1.read();

        if (mavlink_parse_char(
                MAVLINK_COMM_0,
                c,
                &mavlinkMsg,
                &mavlinkStatus))
        {
            if (mavlinkMsg.msgid ==
                MAVLINK_MSG_ID_COMMAND_LONG)
            {
                mavlink_command_long_t cmd;

                mavlink_msg_command_long_decode(
                    &mavlinkMsg,
                    &cmd
                );

                // --------------------------------------------
                // Check target system
                // --------------------------------------------

                if (cmd.target_system !=
                    ARDUINO_SYSTEM_ID)
                {
                    return;
                }

                // --------------------------------------------
                // Check target component
                // --------------------------------------------

                if (cmd.target_component !=
                    ARDUINO_COMPONENT_ID)
                {
                    return;
                }

                Serial.println();
                Serial.println("--------------------------------------");

                Serial.print("COMMAND RECEIVED: ");
                Serial.println(cmd.command);

                // ============================================
                // ESTOP HAS HIGHEST PRIORITY
                // ============================================

                if (cmd.command == ESTOP_COMMAND)
                {
                    sendCommandAck(
                        ESTOP_COMMAND,
                        MAV_RESULT_ACCEPTED
                    );

                    emergencyStop(true);

                    return;
                }

                // ============================================
                // HOME
                // ============================================

                if (cmd.command == HOME_COMMAND)
                {
                    sendCommandAck(
                        HOME_COMMAND,
                        MAV_RESULT_ACCEPTED
                    );

                    goHome(true);

                    return;
                }

                // ============================================
                // STATUS
                // ============================================

                if (cmd.command == STATUS_COMMAND)
                {
                    sendCommandAck(
                        STATUS_COMMAND,
                        MAV_RESULT_ACCEPTED
                    );

                    sendCurrentStatus();

                    return;
                }

                // ============================================
                // PLATFORM COMMAND
                // ============================================

                if (cmd.command == PLATFORM_COMMAND)
                {
                    // Reject if ESTOP active
                    if (motionState == ESTOPPED)
                    {
                        sendCommandAck(
                            PLATFORM_COMMAND,
                            MAV_RESULT_DENIED
                        );

                        sendPlatformStatus(
                            "MOVE REJECTED: ESTOP"
                        );

                        return;
                    }

                    // Reject if currently homing
                    if (motionState == HOMING)
                    {
                        sendCommandAck(
                            PLATFORM_COMMAND,
                            MAV_RESULT_TEMPORARILY_REJECTED
                        );

                        sendPlatformStatus(
                            "MOVE REJECTED: HOMING"
                        );

                        return;
                    }

                    // Try to calculate pose
                    float slideA;
                    float slideB;
                    float slideC;

                    bool valid = solvePose(
                        cmd.param1,
                        cmd.param2,
                        cmd.param3,
                        slideA,
                        slideB,
                        slideC
                    );

                    if (!valid)
                    {
                        sendCommandAck(
                            PLATFORM_COMMAND,
                            MAV_RESULT_DENIED
                        );

                        sendPlatformStatus(
                            "MOVE REJECTED: INVALID POSE"
                        );

                        return;
                    }

                    // Command accepted
                    sendCommandAck(
                        PLATFORM_COMMAND,
                        MAV_RESULT_ACCEPTED
                    );

                    calculateAndMove(
                        cmd.param1,
                        cmd.param2,
                        cmd.param3
                    );

                    return;
                }
            }
        }
    }
}


// ============================================================
//                     PLATFORM MOTION
// ============================================================

void calculateAndMove(
    float pitch,
    float roll,
    float height
)
{
    float slideA;
    float slideB;
    float slideC;

    if (!solvePose(
            pitch,
            roll,
            height,
            slideA,
            slideB,
            slideC))
    {
        return;
    }

    // Save target
    targetPitch  = pitch;
    targetRoll   = roll;
    targetHeight = height;

    targetSlideA = slideA;
    targetSlideB = slideB;
    targetSlideC = slideC;

    // Convert cm to steps
    long stepsA =
        lround(targetSlideA * STEPS_PER_CM);

    long stepsB =
        lround(targetSlideB * STEPS_PER_CM);

    long stepsC =
        lround(targetSlideC * STEPS_PER_CM);

    // Set targets
    motorA.moveTo(stepsA);
    motorB.moveTo(stepsB);
    motorC.moveTo(stepsC);

    motionState = MOVING;

    motionStartTime = millis();

    Serial.println();
    Serial.println("========== MOTION STARTED ==========");

    Serial.print("Pitch  : ");
    Serial.println(targetPitch);

    Serial.print("Roll   : ");
    Serial.println(targetRoll);

    Serial.print("Height : ");
    Serial.println(targetHeight);

    Serial.print("A      : ");
    Serial.println(targetSlideA);

    Serial.print("B      : ");
    Serial.println(targetSlideB);

    Serial.print("C      : ");
    Serial.println(targetSlideC);

    Serial.println("====================================");

    sendPlatformStatus("MOTION STARTED");
}


// ============================================================
//                     POSE SOLVER
// ============================================================

bool solvePose(
    float pitchDeg,
    float rollDeg,
    float height,
    float &slideA,
    float &slideB,
    float &slideC
)
{
    // Height limits
    if (height < MIN_HEIGHT)
    {
        Serial.println("ERROR: Height too low");
        return false;
    }

    if (height > LEG_LENGTH)
    {
        Serial.println("ERROR: Height too high");
        return false;
    }

    // Pitch limits
    if (fabs(pitchDeg) > 30.0f)
    {
        Serial.println("ERROR: Pitch limit");
        return false;
    }

    // Roll limits
    if (fabs(rollDeg) > 30.0f)
    {
        Serial.println("ERROR: Roll limit");
        return false;
    }

    float pitch =
        pitchDeg * PI / 180.0f;

    float roll =
        rollDeg * PI / 180.0f;

    float pitchContribution =
        M_DIST * sin(pitch);

    float rollContribution =
        M_DIST * sin(roll);

    slideA =
        pitchContribution
        + height
        - LEG_LENGTH;

    slideB =
        -0.5f * pitchContribution
        + 0.8660254f * rollContribution
        + height
        - LEG_LENGTH;

    slideC =
        -0.5f * pitchContribution
        - 0.8660254f * rollContribution
        + height
        - LEG_LENGTH;

    // Slide limits
    if (fabs(slideA) > MAX_SLIDE)
        return false;

    if (fabs(slideB) > MAX_SLIDE)
        return false;

    if (fabs(slideC) > MAX_SLIDE)
        return false;

    return true;
}


// ============================================================
//                     MOTION COMPLETION
// ============================================================

void checkMotionComplete()
{
    if (motionState == IDLE)
        return;

    if (motionState == ESTOPPED)
        return;

    // Timeout
    if (millis() - motionStartTime >
        MOTION_TIMEOUT)
    {
        motorA.stop();
        motorB.stop();
        motorC.stop();

        motionState = IDLE;

        Serial.println("MOTION TIMEOUT");

        sendPlatformStatus(
            "MOTION TIMEOUT"
        );

        return;
    }

    // Check all motors
    if (motorA.distanceToGo() == 0 &&
        motorB.distanceToGo() == 0 &&
        motorC.distanceToGo() == 0)
    {
        // ================================================
        // HOME COMPLETE
        // ================================================

        if (motionState == HOMING)
        {
            motorA.setCurrentPosition(0);
            motorB.setCurrentPosition(0);
            motorC.setCurrentPosition(0);

            currentPitch  = 0.0f;
            currentRoll   = 0.0f;
            currentHeight = LEG_LENGTH;

            currentSlideA = 0.0f;
            currentSlideB = 0.0f;
            currentSlideC = 0.0f;

            targetPitch  = 0.0f;
            targetRoll   = 0.0f;
            targetHeight = LEG_LENGTH;

            targetSlideA = 0.0f;
            targetSlideB = 0.0f;
            targetSlideC = 0.0f;

            motionState = IDLE;

            Serial.println();
            Serial.println("========== HOME REACHED ==========");

            sendPlatformStatus(
                "HOME REACHED"
            );

            return;
        }

        // ================================================
        // NORMAL MOTION COMPLETE
        // ================================================

        if (motionState == MOVING)
        {
            currentPitch  = targetPitch;
            currentRoll   = targetRoll;
            currentHeight = targetHeight;

            currentSlideA = targetSlideA;
            currentSlideB = targetSlideB;
            currentSlideC = targetSlideC;

            motionState = IDLE;

            Serial.println();
            Serial.println("========== TARGET REACHED ==========");

            sendPlatformStatus(
                "TARGET REACHED"
            );
        }
    }
}


// ============================================================
//                     HOME
// ============================================================

void goHome(bool announce)
{
    Serial.println();
    Serial.println("========== HOME COMMAND ==========");

    // Replace current targets with home
    motorA.moveTo(0);
    motorB.moveTo(0);
    motorC.moveTo(0);

    motionState = HOMING;

    motionStartTime = millis();

    if (announce)
    {
        sendPlatformStatus(
            "HOME STARTED"
        );
    }
}


// ============================================================
//                     ESTOP
// ============================================================

void emergencyStop(bool announce)
{
    Serial.println();
    Serial.println("========== EMERGENCY STOP ==========");

    motorA.stop();
    motorB.stop();
    motorC.stop();

    /*
       Hold the current motor position as the target.
       NOTE:
       AccelStepper::stop() is controlled deceleration,
       not a true power-cut emergency stop.
    */

    motorA.moveTo(
        motorA.currentPosition()
    );

    motorB.moveTo(
        motorB.currentPosition()
    );

    motorC.moveTo(
        motorC.currentPosition()
    );

    motionState = ESTOPPED;

    if (announce)
    {
        sendPlatformStatus(
            "EMERGENCY STOP"
        );
    }
}


// ============================================================
//                     COMMAND ACK
// ============================================================

void sendCommandAck(
    uint16_t command,
    uint8_t result
)
{
    mavlink_message_t msg;

    mavlink_msg_command_ack_pack(
        ARDUINO_SYSTEM_ID,
        ARDUINO_COMPONENT_ID,
        &msg,
        command,
        result,
        0,      // progress
        0,      // result_param2
        PIXHAWK_SYSTEM_ID,
        PIXHAWK_COMPONENT_ID
    );

    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];

    uint16_t len =
        mavlink_msg_to_send_buffer(
            buffer,
            &msg
        );

    Serial1.write(buffer, len);

    Serial.print("COMMAND ACK -> ");
    Serial.print(command);
    Serial.print(" RESULT=");
    Serial.println(result);
}


// ============================================================
//                     STATUSTEXT
// ============================================================

void sendPlatformStatus(const char *text)
{
    mavlink_message_t msg;

    char statusText[51];

    strncpy(
        statusText,
        text,
        50
    );

    statusText[50] = '\0';

    mavlink_msg_statustext_pack(
        ARDUINO_SYSTEM_ID,
        ARDUINO_COMPONENT_ID,
        &msg,
        MAV_SEVERITY_INFO,
        statusText,
        0,      // id
        0       // chunk_seq
    );

    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];

    uint16_t len =
        mavlink_msg_to_send_buffer(
            buffer,
            &msg
        );

    Serial1.write(
        buffer,
        len
    );
}


// ============================================================
//                     STATUS
// ============================================================

void sendCurrentStatus()
{
    Serial.println();
    Serial.println("======================================");
    Serial.println("          PLATFORM STATUS");
    Serial.println("======================================");

    Serial.print("State       : ");
    Serial.println(getMotionStateName());

    Serial.print("Pitch       : ");
    Serial.println(currentPitch);

    Serial.print("Roll        : ");
    Serial.println(currentRoll);

    Serial.print("Height      : ");
    Serial.println(currentHeight);

    Serial.print("Target P    : ");
    Serial.println(targetPitch);

    Serial.print("Target R    : ");
    Serial.println(targetRoll);

    Serial.print("Target H    : ");
    Serial.println(targetHeight);

    Serial.print("Motor A     : ");
    Serial.println(motorA.currentPosition());

    Serial.print("Motor B     : ");
    Serial.println(motorB.currentPosition());

    Serial.print("Motor C     : ");
    Serial.println(motorC.currentPosition());

    Serial.print("Remain A    : ");
    Serial.println(motorA.distanceToGo());

    Serial.print("Remain B    : ");
    Serial.println(motorB.distanceToGo());

    Serial.print("Remain C    : ");
    Serial.println(motorC.distanceToGo());

    Serial.println("======================================");

    sendPlatformStatus("STATUS REPORT");

    sendPlatformStatus(
        getMotionStateName()
    );

    char buffer[51];

    snprintf(
        buffer,
        sizeof(buffer),
        "PITCH %.2f",
        currentPitch
    );

    sendPlatformStatus(buffer);

    snprintf(
        buffer,
        sizeof(buffer),
        "ROLL %.2f",
        currentRoll
    );

    sendPlatformStatus(buffer);

    snprintf(
        buffer,
        sizeof(buffer),
        "HEIGHT %.2f",
        currentHeight
    );

    sendPlatformStatus(buffer);

    sendPlatformStatus("STATUS END");
}


// ============================================================
//                     STATE NAME
// ============================================================

const char* getMotionStateName()
{
    switch (motionState)
    {
        case IDLE:
            return "IDLE";

        case MOVING:
            return "MOVING";

        case HOMING:
            return "HOMING";

        case ESTOPPED:
            return "ESTOPPED";

        default:
            return "UNKNOWN";
    }
}