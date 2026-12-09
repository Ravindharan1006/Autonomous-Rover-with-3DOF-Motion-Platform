
function result = forward_kinematics(sliderMeasured, initialPose, P)

% Numerical Forward Kinematics
%
% Inputs:
% sliderMeasured : [3x1] slider offsets in metres
% initialPose    : [roll; pitch; centre height]
% P              : platform parameters
%
% Outputs:
% result.roll
% result.pitch
% result.zc
% result.pose
% result.residual
% result.error_mm
% result.exitflag

sliderMeasured = sliderMeasured(:);
initialPose = initialPose(:);

if numel(sliderMeasured) ~= 3 || numel(initialPose) ~= 3
    error('Expected three slider positions and three initial pose values.');
end

% Objective function
objective = @(q) fk_objective(q, sliderMeasured, P);

options = optimset( ...
    'Display','off', ...
    'TolX',1e-10, ...
    'TolFun',1e-14, ...
    'MaxIter',2000, ...
    'MaxFunEvals',5000);

% Solve for platform pose
[q, fval, exitflag] = fminsearch(objective, initialPose, options);

% Calculate reconstructed slider positions
out = inverse_kinematics(q(1), q(2), q(3), P);

residual = out.delta(:) - sliderMeasured;

result.roll = q(1);
result.pitch = q(2);
result.zc = q(3);

result.pose = q;
result.residual = residual;
result.error_mm = norm(residual)*1000;
result.exitflag = exitflag;
result.objective = fval;
result.feasible = out.feasible;

end


function cost = fk_objective(q, sliderMeasured, P)

% Penalise poses outside configured angular limits
penalty = 0;

if abs(q(1)) > P.rollLimit
    penalty = penalty + 1e3*(abs(q(1))-P.rollLimit)^2;
end

if abs(q(2)) > P.pitchLimit
    penalty = penalty + 1e3*(abs(q(2))-P.pitchLimit)^2;
end

% Centre height must be positive and below the illustrative
% home-height bound used in this starter model.
if q(3) <= 0
    penalty = penalty + 1e3*q(3)^2 + 1e3;
elseif q(3) > P.homeHeight
    penalty = penalty + 1e3*(q(3)-P.homeHeight)^2;
end

% Evaluate IK at estimated pose
out = inverse_kinematics(q(1), q(2), q(3), P);

if ~out.feasible
    cost = 1e6 + penalty;
    return;
end

% Difference between estimated and measured slider offsets
residual = out.delta(:) - sliderMeasured;

cost = sum(residual.^2) + penalty;

end
