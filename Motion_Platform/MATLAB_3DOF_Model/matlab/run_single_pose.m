% RUN_SINGLE_POSE  Evaluate and display one commanded platform pose.
clear; clc; close all;
P = platform_params();

% Example command: edit these values for your test.
roll_deg  = 5;
pitch_deg = 4;
centreHeight = 0.410; % metres

out = inverse_kinematics(deg2rad(roll_deg), ...
                         deg2rad(pitch_deg), centreHeight, P);

fprintf('\n--- Inverse kinematics result ---\n');
fprintf('Roll = %.3f deg, Pitch = %.3f deg, Centre height = %.4f m\n', ...
    roll_deg, pitch_deg, centreHeight);
fprintf('Leg | Slider offset (mm) | Steps | Geometric | Travel OK\n');
for i=1:3
    fprintf('%3d | %17.3f | %5d | %9d | %9d\n', i, ...
        1000*out.delta(i), out.steps(i), out.validLeg(i), out.travelOK(i));
end
fprintf('Overall feasible: %d\n', out.feasible);

figure('Name','3DOF Platform Pose');
plot_platform_3d(out,P,gca);
