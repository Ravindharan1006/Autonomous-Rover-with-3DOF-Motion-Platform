
clear; clc; close all;

D = readtable('platform_ik_command_log.csv');

P = platform_params();

N = height(D);

% Extract actuator displacement (convert m to mm)
slider = [D.slider1_m, D.slider2_m, D.slider3_m] * 1000;

% Extract velocity (convert m/s to cm/s)
speed = [D.speed1_mps, D.speed2_mps, D.speed3_mps] * 100;

% Extract acceleration (convert m/s^2 to cm/s^2)
accel = [D.accel1_mps2, D.accel2_mps2, D.accel3_mps2] * 100;

% Configured limits
maxSpeed = P.maxSpeed * 100;
maxAccel = P.maxAccel * 100;

fprintf('\n===== COMBINED MOTION VALIDATION =====\n');

fprintf('\nGeometrically feasible samples: %d / %d\n', ...
    sum(D.feasible), N);

for i = 1:3

    fprintf('\nMOTOR %d\n',i);

    fprintf('Minimum displacement: %.3f mm\n',min(slider(:,i)));
    fprintf('Maximum displacement: %.3f mm\n',max(slider(:,i)));

    fprintf('Maximum speed: %.3f cm/s\n', ...
        max(abs(speed(:,i)),[],'omitnan'));

    fprintf('Maximum acceleration: %.3f cm/s^2\n', ...
        max(abs(accel(:,i)),[],'omitnan'));

    speedOK = all(abs(speed(:,i)) <= maxSpeed | isnan(speed(:,i)));
    accelOK = all(abs(accel(:,i)) <= maxAccel | isnan(accel(:,i)));

    fprintf('Speed limit: %s\n',string(speedOK));
    fprintf('Acceleration limit: %s\n',string(accelOK));

end

% Plot actuator displacement
figure;
plot(D.time_s,slider,'LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Slider displacement (mm)');
title('Combined Motion - Actuator Displacement');
legend('Motor 1','Motor 2','Motor 3');

% Plot actuator velocity
figure;
plot(D.time_s,speed,'LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Velocity (cm/s)');
title('Combined Motion - Actuator Velocity');
legend('Motor 1','Motor 2','Motor 3');

% Plot actuator acceleration
figure;
plot(D.time_s,accel,'LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Acceleration (cm/s^2)');
title('Combined Motion - Actuator Acceleration');
legend('Motor 1','Motor 2','Motor 3');
