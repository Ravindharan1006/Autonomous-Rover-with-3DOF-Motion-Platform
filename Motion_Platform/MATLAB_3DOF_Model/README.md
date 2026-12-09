# MATLAB Modelling and Kinematic Validation of a 3-DOF Motion Platform

## 1. Overview

This directory contains the MATLAB mathematical model and numerical
validation scripts for a three-degree-of-freedom motion platform intended
to reproduce ship-like motion.

The platform motion considered in this model consists of:

- Roll: rotation about the platform X-axis.
- Pitch: rotation about the platform Y-axis.
- Heave: vertical translation of the moving platform.

The current model focuses on the inverse kinematics of a three-actuator
mechanism. It calculates the required radial slider positions for a
specified platform pose.

The work is intended to provide a mathematical foundation for subsequent
motion-platform control, actuator integration and experimental validation.

## 2. Mechanism and modelling assumptions

The current mathematical model assumes:

1. A rigid triangular moving platform.
2. Three upper leg joints located symmetrically around the moving-platform
   centre.
3. Three radial guide rails in the fixed base, separated by 120 degrees.
4. Three fixed-length connecting legs.
5. Lower leg joints that can slide along their respective radial rails.
6. The platform centre is constrained to the vertical axis.
7. Platform yaw is fixed at zero.
8. The three modelled degrees of freedom are roll, pitch and heave.

The connecting legs are allowed to swing laterally relative to their
corresponding radial rails. This lateral component is included in the
leg-length constraint.

These are mathematical assumptions. The actual mechanism dimensions,
joint constraints, rail alignment and mechanical clearances must be
confirmed against the physical platform.

## 3. Coordinate system and rotation convention

All internal lengths are represented in metres and angles in radians.

The platform pose is represented by:

    q = [roll, pitch, zc]

where:

- roll is rotation about the X-axis;
- pitch is rotation about the Y-axis;
- zc is the vertical position of the moving-platform centre.

The rotation convention implemented in the MATLAB model is:

    R = Ry(-pitch) * Rx(roll)

The yaw angle is fixed at zero.

The upper leg-joint coordinates are calculated by transforming their
local moving-platform coordinates using this rotation matrix and adding
the platform-centre translation.

## 4. Inverse kinematics

For each leg, the transformed upper-joint position is resolved into
coordinates aligned with its corresponding radial rail.

Let:

- rho_i be the radial projection of the upper-joint position;
- t_i be its tangential component;
- z_i be its vertical coordinate;
- L be the fixed connecting-leg length;
- a_i be the absolute radial position of the lower slider.

The fixed-leg-length constraint is:

    (a_i - rho_i)^2 + t_i^2 + z_i^2 = L^2

The implemented outward-slider solution is:

    a_i = rho_i + sqrt(L^2 - t_i^2 - z_i^2)

The slider displacement relative to its zero-step reference position is:

    Delta_a_i = a_i - r2

where r2 is the radial position of the lower slider at zero motor steps.

The implementation checks whether the square-root argument is
non-negative and whether the resulting slider positions satisfy the
configured travel limits.

### Pure-heave analytical reference

For a level platform, with zero roll and pitch, and with r1 equal to r2,
the inverse-kinematics solution simplifies to:

    Delta_a = sqrt(L^2 - zc^2)

This expression is used as an analytical reference for the numerical
pure-heave validation.

## 5. MATLAB source files

| File | Purpose |
|---|---|
| platform_params.m | Defines geometry and actuator parameters |
| inverse_kinematics.m | Calculates the three slider positions |
| forward_kinematics.m | Preliminary numerical forward-kinematics solver |
| plot_platform_3d.m | Visualises the platform geometry and leg positions |
| run_single_pose.m | Evaluates and plots an individual platform pose |
| run_trajectory_and_log.m | Generates a combined-motion trajectory and logs results |
| test_pure_heave.m | Tests pure vertical translation |
| test_pure_roll.m | Tests pure roll motion |
| test_pure_pitch.m | Tests pure pitch motion |
| validate_combined_motion.m | Checks combined-motion feasibility and actuator demands |
| test_forward_kinematics.m | Tests forward kinematics at an individual pose |
| validate_forward_kinematics.m | Compares reconstructed and commanded trajectories |

## 6. Current illustrative parameters

The current parameter file uses the following values:

| Parameter | Value | Description |
|---|---:|---|
| r1 | 0.288675 m | Moving-platform centre to upper leg joint |
| r2 | 0.288675 m | Base centre to zero-step slider reference |
| L | 0.490 m | Fixed leg length |
| Rail spacing | 120 degrees | Angular separation of radial rails |
| Slider travel | 0 to 0.330 m | Configured slider displacement range |
| Steps per metre | 200000 | Illustrative motor conversion |
| Maximum speed | 0.020 m/s | Configured actuator speed limit |
| Maximum acceleration | 0.0125 m/s^2 | Configured actuator acceleration limit |
| Roll limit | +/-30 degrees | Configured angular limit |
| Pitch limit | +/-30 degrees | Configured angular limit |

**Important:** These values are illustrative model inputs. They must not
be interpreted as confirmed physical measurements or verified actuator
performance. Replace them with measured mechanism dimensions and
experimentally established actuator limits before hardware deployment.

## 7. Inverse-kinematics validation

The following numerical tests have been performed.

### 7.1 Pure heave

A pure-heave test was performed over 61 samples.

- Geometrically feasible samples: 61/61.
- Numerical inverse-kinematics results were compared with the analytical
  pure-heave expression.
- The user-observed numerical and analytical curves showed an exact fit.

### 7.2 Pure roll

A pure-roll test was performed over 101 samples, with pitch held at zero
and platform height held constant.

- Geometrically feasible samples: 101/101.

### 7.3 Pure pitch

A pure-pitch test was performed over 101 samples, with roll held at zero
and platform height held constant.

- Geometrically feasible samples: 101/101.

### 7.4 Combined motion

A combined roll, pitch and heave trajectory was evaluated over 40 seconds
at a sampling frequency of 20 Hz.

- Total samples: 801.
- Geometrically feasible samples: 801/801.

The recorded maximum actuator demands were:

| Actuator | Maximum speed | Maximum acceleration |
|---|---:|---:|
| Motor 1 | 1.103 cm/s | 0.526 cm/s^2 |
| Motor 2 | 1.956 cm/s | 1.113 cm/s^2 |
| Motor 3 | 1.528 cm/s | 0.829 cm/s^2 |

These values are below the currently configured limits of 2 cm/s and
1.25 cm/s^2.

Motor 2 has the highest calculated speed and acceleration demand in
this trajectory.

These results demonstrate numerical feasibility for the selected
trajectory and illustrative parameters. They do not establish physical
hardware feasibility.

## 8. Forward-kinematics status

A preliminary numerical forward-kinematics implementation has been
developed using MATLAB's fminsearch optimisation routine.

The initial single-pose test reconstructed the commanded pose with
negligible error.

However, the full 801-sample trajectory validation showed:

- Solver successful exits: 801/801.
- Reported feasible samples: 801/801.
- Maximum roll reconstruction error: approximately 0.943 degrees.
- Maximum pitch reconstruction error: approximately 0.011 degrees.
- Maximum height reconstruction error: approximately 0.057 mm.
- Maximum slider residual: approximately 8.161 mm.

Therefore, forward kinematics is currently preliminary and has not
passed full-trajectory reconstruction validation.

Successful optimiser exit flags alone do not establish an accurate
kinematic solution. The optimisation formulation, initialisation,
convergence and residual calculations require further investigation.

## 9. Results and logs

The results/logs directory contains:

- platform_ik_command_log.csv
- platform_ik_command_log.mat
- fk_reconstruction_validation.csv

The inverse-kinematics command log contains the sampled platform pose,
slider positions, motor step commands, calculated velocities,
accelerations and feasibility flags.

The forward-kinematics CSV contains the numerical reconstruction
validation data.

## 10. Running the MATLAB project

Open MATLAB and set the current folder to this directory.

Add the MATLAB source directory to the MATLAB path:

    addpath(fullfile(pwd, 'matlab'))

Run an individual pose:

    run_single_pose

Run the trajectory simulation and generate logs:

    run_trajectory_and_log

Run the individual validation scripts:

    test_pure_heave
    test_pure_roll
    test_pure_pitch
    validate_combined_motion

Run the preliminary forward-kinematics tests:

    test_forward_kinematics
    validate_forward_kinematics

Some scripts generate or overwrite result files. Preserve any results
that you want to retain before rerunning them.

## 11. Current limitations and future work

The current work is a numerical mathematical model, not a complete
hardware-validated motion-platform controller.

The next development stages include:

1. Measure and update the actual platform geometry.
2. Verify the rotation convention and coordinate frames against the
   physical mechanism.
3. Investigate the forward-kinematics reconstruction errors.
4. Develop an independent forward-kinematics formulation.
5. Validate the model over a wider range of platform poses.
6. Incorporate actuator velocity, acceleration and travel constraints
   into trajectory generation.
7. Compare simulated actuator commands with physical platform motion.
8. Integrate the validated model with the existing platform controller.
9. Investigate ship-motion input profiles for realistic motion
   reproduction.

## 12. Scope

This MATLAB project is focused on the mathematical modelling and
kinematic validation of the three-DOF motion platform.

The existing Arduino and MAVLink control implementation is maintained
separately in the parent Motion_Platform directory.
