P = platform_params();

% Pure roll test
pitch = 0;
zc = 0.410;

roll_deg = linspace(-5, 5, 101);
roll = deg2rad(roll_deg);

slider = zeros(length(roll),3);
steps = zeros(length(roll),3);
feasible = false(length(roll),1);

for k = 1:length(roll)

    out = inverse_kinematics(roll(k),pitch,zc,P);

    slider(k,:) = out.delta(:)'*1000;
    steps(k,:) = out.steps(:)';
    feasible(k) = out.feasible;

end

% Plot actuator displacement
figure;
plot(roll_deg,slider,'LineWidth',1.5);
grid on;
xlabel('Roll angle (degrees)');
ylabel('Slider displacement (mm)');
title('Pure Roll - Actuator Displacement');
legend('Motor 1','Motor 2','Motor 3');

% Plot motor step commands
figure;
plot(roll_deg,steps,'LineWidth',1.5);
grid on;
xlabel('Roll angle (degrees)');
ylabel('Motor steps');
title('Pure Roll - Step Commands');
legend('Motor 1','Motor 2','Motor 3');

% Feasibility
fprintf('Geometrically feasible samples: %d / %d\n', ...
    sum(feasible),length(feasible));

% Print centre-position values
[~,idx] = min(abs(roll_deg));

fprintf('\nAt zero roll:\n');
fprintf('Motor 1: %.3f mm\n',slider(idx,1));
fprintf('Motor 2: %.3f mm\n',slider(idx,2));
fprintf('Motor 3: %.3f mm\n',slider(idx,3));
