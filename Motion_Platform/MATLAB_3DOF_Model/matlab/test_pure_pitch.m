
clear; clc; close all;

P = platform_params();

% Pure pitch test
roll = 0;
zc = 0.410;

pitch_deg = linspace(-5, 5, 101);
pitch = deg2rad(pitch_deg);

slider = zeros(length(pitch),3);
steps = zeros(length(pitch),3);
feasible = false(length(pitch),1);

for k = 1:length(pitch)

    out = inverse_kinematics(roll,pitch(k),zc,P);

    slider(k,:) = out.delta(:)'*1000;
    steps(k,:) = out.steps(:)';
    feasible(k) = out.feasible;

end

% Plot actuator displacement
figure;
plot(pitch_deg,slider,'LineWidth',1.5);
grid on;
xlabel('Pitch angle (degrees)');
ylabel('Slider displacement (mm)');
title('Pure Pitch - Actuator Displacement');
legend('Motor 1','Motor 2','Motor 3');

% Plot motor step commands
figure;
plot(pitch_deg,steps,'LineWidth',1.5);
grid on;
xlabel('Pitch angle (degrees)');
ylabel('Motor steps');
title('Pure Pitch - Step Commands');
legend('Motor 1','Motor 2','Motor 3');

% Feasibility
fprintf('Geometrically feasible samples: %d / %d\n', ...
    sum(feasible),length(feasible));

% Print centre-position values
[~,idx] = min(abs(pitch_deg));

fprintf('\nAt zero pitch:\n');
fprintf('Motor 1: %.3f mm\n',slider(idx,1));
fprintf('Motor 2: %.3f mm\n',slider(idx,2));
fprintf('Motor 3: %.3f mm\n',slider(idx,3));
