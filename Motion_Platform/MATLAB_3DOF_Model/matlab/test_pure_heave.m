
clear; clc; close all;

P = platform_params();

% Pure heave test
roll = 0;
pitch = 0;

zc = linspace(0.407, 0.413, 61);

slider = zeros(length(zc),3);
steps = zeros(length(zc),3);
feasible = false(length(zc),1);

for k = 1:length(zc)

    out = inverse_kinematics(roll,pitch,zc(k),P);

    slider(k,:) = out.delta(:)'*1000;
    steps(k,:) = out.steps(:)';
    feasible(k) = out.feasible;

end

% Plot slider displacement
figure;
plot(zc,slider,'LineWidth',1.5);
grid on;
xlabel('Platform centre height (m)');
ylabel('Slider displacement (mm)');
title('Pure Heave - Actuator Displacement');
legend('Motor 1','Motor 2','Motor 3');

% Plot step commands
figure;
plot(zc,steps,'LineWidth',1.5);
grid on;
xlabel('Platform centre height (m)');
ylabel('Motor steps');
title('Pure Heave - Step Commands');
legend('Motor 1','Motor 2','Motor 3');

% Compare theoretical pure-heave solution
theory = sqrt(P.L^2-zc.^2)*1000;

figure;
plot(zc,slider(:,1),'b','LineWidth',1.5);
hold on;
plot(zc,theory,'r--','LineWidth',1.5);
grid on;
xlabel('Platform centre height (m)');
ylabel('Slider displacement (mm)');
title('Numerical IK vs Pure-Heave Analytical Result');
legend('Numerical IK','Analytical solution');

fprintf('Geometrically feasible samples: %d / %d\n', ...
    sum(feasible),length(feasible));
