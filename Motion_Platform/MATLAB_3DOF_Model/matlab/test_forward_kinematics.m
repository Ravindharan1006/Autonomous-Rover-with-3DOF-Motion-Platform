
clear; clc; close all;

P = platform_params();

D = readtable('platform_ik_command_log.csv');

% Select first sample
k = 1;

% Slider offsets in metres
sliderMeasured = [
    D.slider1_m(k);
    D.slider2_m(k);
    D.slider3_m(k)
    ];

% Initial estimate: neutral platform pose
initialPose = [
    0;
    0;
    0.410
    ];

% Run FK
result = forward_kinematics(sliderMeasured, initialPose, P);

% Original commanded pose
actualRoll = deg2rad(D.roll_deg(k));
actualPitch = deg2rad(D.pitch_deg(k));
actualZc = D.centreHeight_m(k);

fprintf('\n===== FORWARD KINEMATICS TEST =====\n');

fprintf('\nOriginal commanded pose:\n');
fprintf('Roll: %.6f deg\n',D.roll_deg(k));
fprintf('Pitch: %.6f deg\n',D.pitch_deg(k));
fprintf('Height: %.6f m\n',actualZc);

fprintf('\nFK reconstructed pose:\n');
fprintf('Roll: %.6f deg\n',rad2deg(result.roll));
fprintf('Pitch: %.6f deg\n',rad2deg(result.pitch));
fprintf('Height: %.6f m\n',result.zc);

fprintf('\nReconstruction errors:\n');
fprintf('Roll error: %.8f deg\n', ...
    rad2deg(result.roll-actualRoll));

fprintf('Pitch error: %.8f deg\n', ...
    rad2deg(result.pitch-actualPitch));

fprintf('Height error: %.8f mm\n', ...
    (result.zc-actualZc)*1000);

fprintf('Slider residual: %.8f mm\n',result.error_mm);

fprintf('FK feasible: %d\n',result.feasible);
fprintf('Solver exit flag: %d\n',result.exitflag);
