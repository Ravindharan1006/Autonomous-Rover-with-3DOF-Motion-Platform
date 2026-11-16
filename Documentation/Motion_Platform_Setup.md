# Motion Platform Setup: Pixhawk-to-Arduino MAVLink Control

This document describes the current Pixhawk-to-Arduino MAVLink control
path for the three-actuator motion platform.

> **Important scope note:** The mechanism is described as a 6-DOF motion
> platform, but the current firmware calculates and commands three
> independent actuator displacements (A, B and C). Do not describe the
> present controller as independently actuating six legs.

## 1. System connection overview

``` mermaid
flowchart LR
    PC["Windows PC<br/>Python + pymavlink"]
    FC["Pixhawk<br/>MAVLink serial interface"]
    LC["Logic-level converter<br/>verify voltage sides"]
    ARD["Arduino platform controller"]
    A["Stepper driver A"]
    B["Stepper driver B"]
    C["Stepper driver C"]
    MA["Actuator / motor A"]
    MB["Actuator / motor B"]
    MC["Actuator / motor C"]

    PC <-->|"USB / MAVLink connection<br/>as configured in Python"| FC
    FC <-->|"TELEM2 serial<br/>57600 baud at Arduino Serial1"| LC
    LC <-->|"UART TX/RX + ground"| ARD
    ARD -->|"STEP 9 / DIR 8"| A --> MA
    ARD -->|"STEP 7 / DIR 6"| B --> MB
    ARD -->|"STEP 5 / DIR 4"| C --> MC
```

The diagram shows functional connections. Verify the exact Pixhawk
TELEM2 pinout, converter voltage sides, TX-to-RX crossing, ground,
Arduino board voltage and driver input requirements against the
hardware.

## 2. Known communication configuration

  Parameter                         Current documented value
  --------------------------------- --------------------------
  Arduino MAVLink system ID         `42`
  Arduino MAVLink component ID      `191`
  Pixhawk target system ID          `1`
  Pixhawk target component ID       `1`
  Platform command ID               `31010`
  Home command ID                   `31011`
  Status command ID                 `31012`
  Emergency-stop command ID         `31013`
  Python USB serial example         `COM11`
  Python USB baud rate              `115200`
  Arduino `Serial1` / TELEM2 baud   `57600`

The PC-to-Pixhawk connection and Pixhawk-to-Arduino serial connection
are separate links. Set the PC connection in the Python script to match
the actual device and port. The baud rates above apply to the
corresponding links, not automatically to every serial connection.

## 3. Arduino stepper pin assignments

The current Arduino firmware uses AccelStepper drivers with these pin
assignments:

  Actuator     STEP pin   DIR pin
  ---------- ---------- ---------
  A                  D9        D8
  B                  D7        D6
  C                  D5        D4

Check that the selected Arduino board exposes these pins and that the
stepper-driver input wiring matches the code. The driver power terminals
and motor coil wiring must be taken from the actual driver and motor
datasheets.

## 4. Basic communication test

The repository contains the basic communication files:

-   Arduino:
    `Motion_Platform/Arduino/platform_basic_command/platform_basic_command.ino`
-   Python: `Motion_Platform/Pymavlink/Pixhawk_connection.py`
-   Python: `Motion_Platform/Pymavlink/Platform_basic_command.py`

Recommended sequence:

1.  Keep the platform mechanically supported and clear of obstructions.
2.  Check the Pixhawk, Arduino and converter supply/logic voltage
    compatibility.
3.  Connect the Pixhawk serial port to the converter and Arduino UART as
    per the verified wiring.
4.  Connect the PC to the Pixhawk using the serial/telemetry path
    configured in the Python script.
5.  Upload the basic Arduino command sketch.
6.  Run the Python connection test.
7.  Confirm that the expected heartbeat/system IDs are detected.
8.  Send a status request and confirm that the Arduino response is
    received.
9.  Only after communication is reliable, proceed to the
    motion-controller firmware.

Example Windows command:

``` powershell
python .\Motion_Platform\Pymavlink\Pixhawk_connection.py
```

Adjust the path to match the actual repository location and script name.

## 5. Platform controller

The current controller files are:

-   Arduino:
    `Motion_Platform/Arduino/Platform_Controller_MAVLink/Platform_Controller_MAVLink.ino`
-   Python: `Motion_Platform/Pymavlink/Platform_Controller_MAVLink.py`

The Arduino controller:

-   Receives MAVLink commands.
-   Calculates three actuator displacements from requested pitch, roll
    and height.
-   Commands three AccelStepper instances.
-   Reports status text such as `READY`, `MOTION STARTED`,
    `TARGET REACHED`, `HOME REACHED` and `EMERGENCY STOP`.

The Python program provides command and monitoring functions, including
pose commands, status, home, AUTO sequence and emergency stop.

## 6. Current geometric and motion parameters

The values below are documented from the current firmware. Re-check them
against the latest source before changing the mechanism.

  Parameter                                                Value
  ---------------------------- ---------------------------------
  Triangle side length                                     50 cm
  `M_DIST`                                 `(sqrt(3)/2) × 50 cm`
  Leg length                                               49 cm
  Maximum slide                                            33 cm
  Minimum calculated height         `sqrt(49² − 33²)` ≈ 36.23 cm
  Steps per cm                                              2000
  Maximum step rate                                 4000 steps/s
  Acceleration                                     2500 steps/s²
  Motion timeout                                            30 s
  Nominal software home pose     pitch 0°, roll 0°, height 49 cm

The current inverse-kinematics calculation is:

``` text
pitchRad = pitchDeg * PI / 180
rollRad  = rollDeg  * PI / 180

pitchContribution = M_DIST * sin(pitchRad)
rollContribution  = M_DIST * sin(rollRad)

slideA = pitchContribution + height - LEG_LENGTH
slideB = -0.5 * pitchContribution
         + 0.8660254 * rollContribution
         + height - LEG_LENGTH
slideC = -0.5 * pitchContribution
         - 0.8660254 * rollContribution
         + height - LEG_LENGTH
```

The firmware checks the requested pose against its programmed pitch,
roll, height and slide limits. Passing those geometric checks does not
prove that every transition is mechanically safe or achievable at the
configured speed and acceleration. Validate small movements first and
inspect the mechanism.

## 7. Operating sequence

1.  Verify that the platform is mechanically clear and supported.
2.  Power the control electronics and motor drivers according to the
    hardware power plan.
3.  Confirm MAVLink communication.
4.  Send a status request and confirm the Arduino is ready.
5.  Use the basic command test before using the full controller.
6.  Test one small pose at a time.
7.  Confirm that all three actuators move in the expected direction.
8.  Test the software HOME routine only when it is safe to return to the
    configured zero position.
9.  Test ESTOP with the platform unloaded or under controlled test
    conditions.
10. Run an AUTO sequence only after manual movement, status reporting
    and stop behavior are verified.

## 8. HOME and ESTOP behavior

### HOME

The current firmware commands all three actuators to their software zero
positions and then resets their software position references. Unless
physical homing sensors are installed and read by the firmware, this is
**not sensor-based homing** and does not independently establish the
true mechanical origin.

### ESTOP

The current firmware uses `AccelStepper.stop()`. This requests
controlled deceleration; it is not an immediate motor-power cut and
should not be treated as a safety-rated emergency stop.

Provide an accessible hardware emergency power-disconnect or properly
designed safety circuit appropriate to the mechanism. Test it
independently of the software command.

## 9. Wiring diagram checklist

Before finalizing `Media/Wiring_Diagrams/Motion_Platform_Wiring.png`,
verify and label:

-   Pixhawk TELEM2 pin names: TX, RX, GND and supply pin (if used)
-   Which side of the logic-level converter connects to each device
-   Converter channel direction and voltage ratings
-   Arduino UART pins used by `Serial1`
-   Arduino STEP/DIR pins for all three drivers
-   Driver logic supply and motor supply
-   Stepper motor coil pairs
-   Common ground and power distribution
-   Physical emergency-stop / power-isolation arrangement

Do not connect a Pixhawk supply pin to an Arduino or converter supply
input unless the electrical design explicitly requires it.

## 10. Troubleshooting

  -----------------------------------------------------------------------
  Symptom                             Checks
  ----------------------------------- -----------------------------------
  No heartbeat                        COM port, baud rate, cable, Pixhawk
                                      serial configuration and MAVLink
                                      routing

  Commands sent but no movement       Target system/component IDs,
                                      command ID, Arduino parser and
                                      driver enable/power

  Arduino status not received         Return UART path, TX/RX crossing,
                                      converter direction and ground

  One actuator moves incorrectly      STEP/DIR pin mapping, driver
                                      wiring, motor coil pairs and
                                      mechanical binding

  Pose rejected                       Pitch/roll/height limits and
                                      calculated slide bounds in the
                                      firmware

  Motion times out                    Mechanical load, binding, supply,
                                      acceleration, speed and timeout
                                      configuration

  HOME does not reach physical origin Confirm whether physical limit/home
                                      sensors are installed and
                                      implemented
  -----------------------------------------------------------------------

## 11. Test record

For every test, record the Arduino firmware revision, Python script
revision, COM port, baud rates, requested pose, status messages and
observed actuator behavior. Keep the original test scripts unchanged in
version control when possible; use separate copies or branches for
experiments.
