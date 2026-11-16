# Rover Setup: Pixhawk, Arduino PWM Interface and BLDC Controllers

This document records the staged procedure for connecting the Pixhawk to
the rover's Arduino PWM interface and BLDC motor controllers.

> **Wiring limitation:** The exact Arduino input pins, output pins,
> motor-controller signal type, power wiring and connector pinout must
> be taken from the current Arduino sketch and checked against the
> physical hardware. They are intentionally not guessed here.

## 1. System connection overview

``` mermaid
flowchart LR
    FC["Pixhawk<br/>ArduRover"]
    UNO["Arduino Uno R4<br/>PWM input / conversion"]
    LEFT["Left BLDC controller"]
    RIGHT["Right BLDC controller"]
    LM["Left wheel motor"]
    RM["Right wheel motor"]
    BAT["Battery / power distribution"]

    FC -->|"MAIN OUT: PWM<br/>Output 1 and Output 3"| UNO
    UNO -->|"Left motor command<br/>verify signal type and pin"| LEFT
    UNO -->|"Right motor command<br/>verify signal type and pin"| RIGHT
    LEFT --> LM
    RIGHT --> RM
    BAT --> FC
    BAT --> LEFT
    BAT --> RIGHT
    BAT -->|"Arduino supply via suitable regulator"| UNO
```

This is a functional connection diagram, not a complete electrical
schematic. Confirm whether the Arduino-to-controller interface is PWM,
analog, serial or another signal by inspecting the actual sketch and
motor-controller documentation.

## 2. Pixhawk output configuration

The documented ArduRover output assignments are:

  Parameter             Value Meaning
  ------------------- ------- ----------------
  `SERVO1_FUNCTION`      `73` Throttle Left
  `SERVO3_FUNCTION`      `74` Throttle Right

Use Mission Planner or the appropriate ArduPilot parameter interface to
set and verify these values.

Reference: [ArduPilot Rover motor and servo
configuration](https://ardupilot.org/rover/docs/rover-motor-and-servo-configuration.html).

### Safety switch and output power

1.  Power the servo rail using the correct battery or regulated supply
    arrangement for the hardware.
2.  Confirm that the supply voltage and polarity are appropriate for the
    Pixhawk servo rail and connected equipment.
3.  Enable/release the safety switch as required so that PWM outputs are
    permitted.
4.  Keep the wheels raised or the rover mechanically restrained during
    initial signal checks.

**Important:** Do not assume the Pixhawk servo rail powers the Arduino
or BLDC controllers. Check the power architecture and avoid connecting
two power sources in a way that back-feeds either device.

## 3. Verify Pixhawk PWM outputs

1.  Connect to the Pixhawk using MAVProxy or Mission Planner.
2.  Send a controlled steering/throttle command only when the rover is
    safely restrained.
3.  Observe the output in Mission Planner or inspect `SERVO_OUTPUT_RAW`
    telemetry.
4.  Confirm that the expected output channels change and that the
    measured PWM values are plausible for the configured output range.
5.  Verify the output assignment and wiring before connecting the motor
    controllers.

Example MAVProxy inspection:

``` text
watch SERVO_OUTPUT_RAW
```

The exact MAVProxy command syntax and message display may vary with the
installed version. Do not infer physical pin numbering solely from a
telemetry field without checking the Pixhawk output mapping.

## 4. Progressive test sequence

Run the tests in this order. Each test isolates a different part of the
signal chain.

  ----------------------------------------------------------------------------------------------------------
                         Order Test folder                          Purpose
  ---------------------------- ------------------------------------ ----------------------------------------
                             1 `Rover/Speed_input_test_oct28/`      Validate the Arduino-to-controller
                                                                    command path, motor controller and wheel
                                                                    response

                             2 `Rover/PWM_conversion_test/`         Test PWM simulation and conversion; the
                                                                    original notes mention checking D2 and
                                                                    D9

                             3 `Rover/Pixhawk_PWM_test/`            Verify PWM input from Pixhawk to Arduino
                                                                    Uno R4

                             4 `Rover/Pixhawk_to_Controller_PWM/`   Verify the complete
                                                                    Pixhawk-to-Arduino-to-motor-controller
                                                                    path
  ----------------------------------------------------------------------------------------------------------

For each test:

1.  Read the sketch comments and identify the configured pins.
2.  Confirm signal ground and supply voltage.
3.  Upload the intended test sketch.
4.  Start with neutral/zero command values.
5.  Apply a small command and observe the output.
6.  Confirm direction and response before increasing command magnitude.
7.  Record the test result and any pin or parameter changes.

### D2 and D9 note

The existing project notes specifically call out D2 and D9 for the PWM
conversion test. Confirm their exact roles from the
`PWM_conversion_test` source before wiring; this document does not
assume which pin is input or output.

## 5. Final rover validation

Before autonomous operation:

-   Confirm `SERVO1_FUNCTION=73` and `SERVO3_FUNCTION=74`.
-   Confirm the correct Pixhawk outputs are connected to the Arduino
    input pins.
-   Confirm the Arduino output interface matches the BLDC controller
    input specification.
-   Verify left and right motor direction independently.
-   Verify neutral command behavior and failsafe behavior.
-   Secure all wiring and strain relief.
-   Test at low speed with the wheels clear of the ground before a
    ground test.

## 6. Wiring diagram still to be completed

Place a verified pin-to-pin drawing in:

`Media/Wiring_Diagrams/Rover_Wiring.png`

The drawing should identify:

-   Pixhawk output connector and channel numbers
-   Signal, ground and servo-rail power pins
-   Arduino Uno R4 input/output pin numbers
-   Any signal-conditioning or level-conversion circuit
-   Left and right motor-controller signal terminals
-   Battery and regulated power rails
-   Common-ground arrangement

Do not publish an unverified wiring drawing as a build instruction.

## 7. Troubleshooting checklist

  -----------------------------------------------------------------------
  Symptom                             Checks
  ----------------------------------- -----------------------------------
  No PWM output                       Safety state, servo-rail supply,
                                      output function, output mapping and
                                      arming state

  PWM visible in telemetry but absent Signal/ground wiring, connector
  at Arduino                          orientation, selected channel and
                                      Arduino input pin

  Arduino reads PWM but controller    Arduino output pin, signal format,
  does not respond                    controller input mode and common
                                      ground

  Motor direction is reversed         Controller configuration or
                                      documented direction handling in
                                      firmware

  One side responds only              Repeat the signal path test
                                      independently for each side

  Arduino resets during motor         Supply regulation, grounding,
  operation                           electrical noise and wiring
                                      separation
  -----------------------------------------------------------------------

## 8. Test record

Record the date, firmware version, Pixhawk parameter file, wiring
revision, test result and observed PWM values for each test. Keep test
logs out of the source folders unless they are small, useful and free of
private or sensitive data.
