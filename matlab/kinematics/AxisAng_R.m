function [a, alpha] = AxisAng_R(R)
%AXISANG_R Extract unit axis and rotation angle from R in SO(3).
%   [a, alpha] = AXISANG_R(R) returns a 1x3 unit axis vector a and angle
%   alpha in [0, pi], handling alpha = 0 and alpha = pi singularities.

vee = [R(3,2) - R(2,3), R(1,3) - R(3,1), R(2,1) - R(1,2)];
alpha = atan2(norm(vee) / 2, (trace(R) - 1) / 2);

if alpha < 1e-12
    a = [1, 0, 0];
    alpha = 0;
    return;
end

A = (R - R') / 2;
if norm(A, 'fro') < 1e-10
    % Rotation by pi: extract non-zero column of (I + R) and normalize
    Temp = eye(3) + R;
    colNorms = vecnorm(Temp, 2, 1);
    [~, idx] = max(colNorms);
    v = Temp(:, idx);
    a = (v / norm(v))';
else
    a = vee / norm(vee);
end
end
