function out = inverse_kinematics(roll, pitch, zc, P)
% INVERSE_KINEMATICS  Fixed-leg / radial-slider inverse kinematics.
% Inputs: roll, pitch [rad], centre height zc [m], parameter struct P.
% Rotation convention: R = Ry(-pitch) * Rx(roll).
%
% Returns absolute slider radii a [m], offsets from zero-step reference
% delta [m], motor steps, transformed upper joints and feasibility details.

alpha = P.railAngles(:);
r1 = P.r1; r2 = P.r2; L = P.L;

Rx = [1 0 0;
      0 cos(roll) -sin(roll);
      0 sin(roll)  cos(roll)];

Ry_m = [cos(pitch) 0 -sin(pitch);
        0          1  0;
        sin(pitch) 0  cos(pitch)];

R = Ry_m * Rx;
c = [0; 0; zc];

a = zeros(3,1); delta = zeros(3,1);
rho = zeros(3,1); tang = zeros(3,1); zi = zeros(3,1);
radicand = zeros(3,1); validLeg = true(3,1);
B = zeros(3,3); A = zeros(3,3);

for i = 1:3
    u = [cos(alpha(i)); sin(alpha(i)); 0];
    n = [-sin(alpha(i)); cos(alpha(i)); 0];

    p = [r1*cos(alpha(i)); r1*sin(alpha(i)); 0];
    B(:,i) = c + R*p;

    rho(i) = dot(B(1:2,i), u(1:2));
    tang(i) = dot(B(1:2,i), n(1:2));
    zi(i) = B(3,i);

    radicand(i) = L^2 - zi(i)^2 - tang(i)^2;
    if radicand(i) < 0
        validLeg(i) = false;
        a(i) = NaN;
        delta(i) = NaN;
    else
        a(i) = rho(i) + P.branch*sqrt(radicand(i));
        delta(i) = a(i) - r2;
        A(:,i) = a(i)*u;
    end
end

steps = round(delta * P.stepsPerMetre);
travelOK = validLeg & (delta >= P.sliderMin) & (delta <= P.sliderMax);
angleOK = abs(roll) <= P.rollLimit && abs(pitch) <= P.pitchLimit;

out.roll = roll; out.pitch = pitch; out.zc = zc;
out.R = R; out.upperJoints = B; out.lowerFeet = A;
out.a = a; out.delta = delta; out.steps = steps;
out.rho = rho; out.tangential = tang; out.jointHeight = zi;
out.radicand = radicand; out.validLeg = validLeg;
out.travelOK = travelOK; out.angleOK = angleOK;
out.feasible = all(travelOK) && angleOK;
end
