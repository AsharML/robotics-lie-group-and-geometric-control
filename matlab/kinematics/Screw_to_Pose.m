function T = Screw_to_Pose(p, a, alpha, h)
%SCREW_TO_POSE Construct rigid transformation T in SE(3) from screw parameters.
%   T = SCREW_TO_POSE(p, a, alpha, h) computes the pose for screw axis
%   direction a, point p on the axis, rotation angle alpha, and pitch h.
S_a = alpha * skew(a);
S_exp = expm(S_a);
T = [S_exp, (eye(3) - S_exp) * p(:) + h * alpha * a(:); 0, 0, 0, 1];
end
