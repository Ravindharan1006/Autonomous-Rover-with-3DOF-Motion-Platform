# System Architecture

## 1. Overview

The project combines a two-wheel skid-steering BLDC rover with a
three-actuator motion platform. The rover and platform have distinct
control paths and should be tested independently before combined
operation.

## 2. Functional architecture

``` mermaid
flowchart TB
    subgraph NAV["Rover navigation and propulsion"]
        GCS["Mission Planner"]
        AP["Pixhawk running ArduRover"]
        RIO["Arduino Uno R4"]
        MC["BLDC motor controllers"]
        WM["Left and right wheel motors"]
        GCS <-->|"Telemetry and setup"| AP
        AP -->|"PWM outputs"| RIO
        RIO -->|"Controller command signals"| MC
        MC --> WM
    end

    subgraph MOTION["Motion platform"]
        PY["Windows PC<br/>Python pymavlink"]
        PFC["Pixhawk MAVLink serial interface"]
        CONV["Logic-level converter"]
        MCU["Platform Arduino"]
        DRV["Three stepper drivers"]
        ACT["Actuators A, B and C"]
        PY <-->|"MAVLink connection"| PFC
        PFC <-->|"Serial"| CONV
        CONV <-->|"UART"| MCU
        MCU --> DRV --> ACT
    end

    ACT -.->|"Mechanical support / simulated platform motion"| WM
```

## 3. Control-path distinction

### Rover

The Pixhawk runs ArduRover and produces left/right throttle PWM outputs.
The documented parameter assignments are `SERVO1_FUNCTION=73` (Throttle
Left) and `SERVO3_FUNCTION=74` (Throttle Right). The Arduino Uno R4
reads and processes the signals and interfaces with the motor
controllers.

### Motion platform

The Python program on the Windows PC communicates through the configured
Pixhawk MAVLink path. The Pixhawk serial interface connects to the
platform Arduino through the level-conversion hardware used in the
project. The Arduino calculates three actuator displacements and drives
three stepper drivers.

## 4. Platform command identifiers

  Command                       ID
  ------------------------ -------
  Platform pose command      31010
  Home command               31011
  Status command             31012
  Emergency stop command     31013

Arduino MAVLink IDs: system `42`, component `191`. Pixhawk target IDs in
the current Python implementation: system `1`, component `1`.

## 5. Known platform actuator interface

  Actuator     STEP   DIR
  ---------- ------ -----
  A              D9    D8
  B              D7    D6
  C              D5    D4

These are Arduino firmware pin assignments, not the motor-driver
power-terminal pinout.

## 6. Integration considerations

-   The rover propulsion controller and motion-platform controller are
    separate systems.
-   Establish a safe startup and shutdown order.
-   Confirm that the rover cannot drive unexpectedly while the platform
    is moving.
-   Check structural stability, centre of gravity, cable routing and
    mechanical travel limits.
-   Ensure the rover and platform have suitable independent power
    distribution and protection.
-   Add an interlock or coordinated control strategy before unattended
    integrated operation.

## 7. Diagram and photo assets

Store verified drawings and photographs in:

-   `Media/Wiring_Diagrams/`
-   `Media/Project_Photos/`

Recommended images:

1.  Overall assembled rover-on-platform photograph.
2.  Pixhawk-to-Arduino rover PWM interface.
3.  Arduino-to-BLDC controller connections.
4.  Pixhawk-to-platform-Arduino MAVLink connection.
5.  Three stepper-driver and actuator connections.
6.  Power distribution and emergency power isolation.

Annotate each image with connector names, signal direction, voltage
level and ground reference. Do not rely on wire colour alone.
