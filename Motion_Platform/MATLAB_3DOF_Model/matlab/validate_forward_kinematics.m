
clear; clc; close all;

P = platform_params();
D = readtable('platform_ik_command_log.csv');

N = height(D);

% Original commanded poses
actualRoll = deg2rad(D.roll_deg);
actualPitch = deg2rad(D.pitch_deg);
actualZc = D.centreHeight_m;

% Measured actuator slider offsets
sliderMeasured = [
    D.slider1_m, ...
    D.slider2_m, ...
    D.slider3_m
];

% Storage
fkPose = zeros(N,3);
residual_mm = zeros(N,1);
solverExit = zeros(N,1);
fkFeasible = false(N,1);

% Initial estimate
initialPose = [0; 0; 0.410];

fprintf('Running FK for %d samples...\n',N);

for k = 1:N

    measured = sliderMeasured(k,:)';

    result = forward_kinematics(measured,initialPose,P);

    fkPose(k,:) = result.pose(:)';
    residual_mm(k) = result.error_mm;
    solverExit(k) = result.exitflag;
    fkFeasible(k) = result.feasible;

    % Warm start next sample
    initialPose = result.pose(:);

end

% Reconstructed poses
fkRoll = fkPose(:,1);
fkPitch = fkPose(:,2);
fkZc = fkPose(:,3);

% Reconstruction errors
rollError_deg = rad2deg(fkRoll-actualRoll);
pitchError_deg = rad2deg(fkPitch-actualPitch);
heightError_mm = (fkZc-actualZc)*1000;

fprintf('\n===== FULL TRAJECTORY FK VALIDATION =====\n');

fprintf('Total samples: %d\n',N);
fprintf('FK feasible samples: %d / %d\n', ...
    sum(fkFeasible),N);
fprintf('Successful solver exits: %d / %d\n', ...
    sum(solverExit > 0),N);

fprintf('\nMaximum absolute reconstruction errors:\n');

fprintf('Roll: %.8f deg\n',max(abs(rollError_deg)));
fprintf('Pitch: %.8f deg\n',max(abs(pitchError_deg)));
fprintf('Height: %.8f mm\n',max(abs(heightError_mm)));
fprintf('Slider residual: %.8f mm\n',max(residual_mm));

% Pose comparison plots
figure;

subplot(3,1,1);
plot(D.time_s,rad2deg(actualRoll),'b', ...
     D.time_s,rad2deg(fkRoll),'r--','LineWidth',1.3);
grid on;
ylabel('Roll (deg)');
legend('Commanded','FK reconstructed');

subplot(3,1,2);
plot(D.time_s,rad2deg(actualPitch),'b', ...
     D.time_s,rad2deg(fkPitch),'r--','LineWidth',1.3);
grid on;
ylabel('Pitch (deg)');
legend('Commanded','FK reconstructed');

subplot(3,1,3);
plot(D.time_s,actualZc,'b', ...
     D.time_s,fkZc,'r--','LineWidth',1.3);
grid on;
xlabel('Time (s)');
ylabel('Height (m)');
legend('Commanded','FK reconstructed');

sgtitle('Forward Kinematics - Pose Reconstruction');

% Reconstruction error plots
figure;

subplot(3,1,1);
plot(D.time_s,rollError_deg,'LineWidth',1.3);
grid on;
ylabel('Roll error (deg)');

subplot(3,1,2);
plot(D.time_s,pitchError_deg,'LineWidth',1.3);
grid on;
ylabel('Pitch error (deg)');

subplot(3,1,3);
plot(D.time_s,heightError_mm,'LineWidth',1.3);
grid on;
xlabel('Time (s)');
ylabel('Height error (mm)');

sgtitle('Forward Kinematics - Reconstruction Errors');

% Export validation data
validationResults = table( ...
    D.time_s, ...
    D.roll_deg,rad2deg(fkRoll),rollError_deg, ...
    D.pitch_deg,rad2deg(fkPitch),pitchError_deg, ...
    actualZc,fkZc,heightError_mm, ...
    residual_mm,solverExit,fkFeasible);

writetable(validationResults, ...
    'fk_reconstruction_validation.csv');

fprintf('\nValidation data saved to fk_reconstruction_validation.csv\n');
