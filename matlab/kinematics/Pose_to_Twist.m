function [Tw, w, v] = Pose_to_Twist(T)
%POSE_TO_TWIST Matrix logarithm on SE(3) extracting twist [Tw] and (w, v).
%   [Tw, w, v] = POSE_TO_TWIST(T) returns the 4x4 se(3) twist matrix
%   Tw = [skew(w), v; 0 0 0 0], 3x1 exponential coordinates w = a*theta,
%   and 3x1 linear twist component v = G^{-1}(theta) * p * theta.

R = T(1:3, 1:3);
p = T(1:3, 4);
[a, theta] = AxisAng_R(R);

if theta < 1e-10
    w = zeros(3, 1);
    v = p;
    Tw = [zeros(3), v; 0, 0, 0, 0];
    return;
end

w_h = a(:);
w = w_h * theta;
G_inv = (1 / theta) * eye(3) - 0.5 * skew(w_h) + ...
    (1 / theta - 0.5 * cot(theta / 2)) * skew2(w_h);
v_bar = G_inv * p;
v = v_bar * theta;

Tw = [skew(w), v; 0, 0, 0, 0];
end
