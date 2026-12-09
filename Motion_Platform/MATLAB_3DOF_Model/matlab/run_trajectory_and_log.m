% RUN_TRAJECTORY_AND_LOG  Animate a commanded trajectory and log IK outputs.
clear; clc; close all;
P = platform_params();

% Example smooth test trajectory. This is a software test, not a sea-state
% command profile. Keep amplitudes conservative until hardware is validated.
T = 40;
fs = 20;
t = (0:1/fs:T)';

scale = 3.3;

roll = deg2rad(4) * sin(2*pi*(0.25/scale)*t);

pitch = deg2rad(3) * sin(2*pi*(0.20/scale)*t + 0.4);

zc = 0.410 + 0.003*sin(2*pi*(0.25/scale)*t + 0.2);

N = numel(t);
delta = nan(N,3); steps = nan(N,3);
feasible = false(N,1);
speed = nan(N,3); accel = nan(N,3);

fig = figure('Name','3DOF Platform Animation');
ax = axes(fig);

for k=1:N
    out = inverse_kinematics(roll(k),pitch(k),zc(k),P);
    delta(k,:) = out.delta(:)';
    steps(k,:) = out.steps(:)';
    feasible(k) = out.feasible;

    plot_platform_3d(out,P,ax);
    title(ax,sprintf('t = %.2f s | feasible = %d',t(k),out.feasible));
    drawnow;

    if k>1
        dt = t(k)-t(k-1);
        speed(k,:) = (delta(k,:)-delta(k-1,:))/dt;
    end
end
for k=2:N
    dt=t(k)-t(k-1);
    accel(k,:)=(speed(k,:)-speed(k-1,:))/dt;
end

% Command log: one row per timestamp, one set of values per actuator.
logTable = table(t,rad2deg(roll),rad2deg(pitch),zc, ...
    delta(:,1),delta(:,2),delta(:,3), ...
    steps(:,1),steps(:,2),steps(:,3), ...
    speed(:,1),speed(:,2),speed(:,3), ...
    accel(:,1),accel(:,2),accel(:,3),feasible, ...
    'VariableNames',{'time_s','roll_deg','pitch_deg','centreHeight_m', ...
    'slider1_m','slider2_m','slider3_m', ...
    'steps1','steps2','steps3', ...
    'speed1_mps','speed2_mps','speed3_mps', ...
    'accel1_mps2','accel2_mps2','accel3_mps2','feasible'});

writetable(logTable,'platform_ik_command_log.csv');
save('platform_ik_command_log.mat','logTable','P','t','roll','pitch','zc');

figure('Name','Slider offsets');
plot(t,delta*1000,'LineWidth',1.3); grid on;
xlabel('Time (s)'); ylabel('Slider offset (mm)');
legend('Actuator 1','Actuator 2','Actuator 3');

figure('Name','Motor step commands');
plot(t,steps,'LineWidth',1.2); grid on;
xlabel('Time (s)'); ylabel('Commanded steps');
legend('Motor 1','Motor 2','Motor 3');

disp('Saved platform_ik_command_log.csv and platform_ik_command_log.mat');
