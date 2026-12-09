function P = platform_params()
% PLATFORM_PARAMS  Geometry and actuator parameters for the 3-DOF platform.
% All lengths are in metres; angles are in radians internally.
%
% IMPORTANT: Replace the illustrative dimensions with measured dimensions.
% r1: moving-platform centre to each upper leg joint
% r2: base centre to each lower slider at zero motor steps
% L : fixed leg joint-centre-to-joint-centre length

P.r1 = 0.288675;       % m, illustrative: 50 cm equilateral triangle radius
P.r2 = 0.288675;       % m, illustrative only; measure on your mechanism
P.L  = 0.490;          % m, illustrative leg length

P.railAngles = deg2rad([0, 120, 240]); % radial rails in base XY plane
P.sliderMin = 0.000;    % m, allowable offset from zero-step reference
P.sliderMax = 0.330;    % m, illustrative available travel

P.stepsPerMetre = 200000; % 2000 steps/cm = 200000 steps/m
P.maxSpeed = 0.020;       % m/s, illustrative firmware limit
P.maxAccel = 0.0125;      % m/s^2, illustrative firmware limit

P.homeHeight = P.L;       % m; only a true home if r1 == r2 and geometry agrees
P.rollLimit = deg2rad(30);
P.pitchLimit = deg2rad(30);

% IK branch: lower slider lies outward of the upper joint radial projection.
P.branch = +1;
end
