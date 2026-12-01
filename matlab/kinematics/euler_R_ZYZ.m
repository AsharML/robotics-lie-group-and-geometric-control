function R_combined = euler_R_ZYZ(alpha, beta, gamma, ang)
%EULER_R_ZYZ Convert ZYZ Euler angles (alpha, beta, gamma) to SO(3).
%   R_combined = EULER_R_ZYZ(alpha, beta, gamma, ang) returns Rz(alpha)*Ry(beta)*Rz(gamma).
%   Pass ang = 'd' for degrees or 'r' (default) for radians.
if nargin >= 4 && any(strcmpi(ang, {'d', 'deg', 'degree', 'degrees'}))
    alpha = alpha * pi / 180;
    beta = beta * pi / 180;
    gamma = gamma * pi / 180;
end

R_alpha = [cos(alpha), -sin(alpha), 0; sin(alpha), cos(alpha), 0; 0, 0, 1];
R_beta = [cos(beta), 0, sin(beta); 0, 1, 0; -sin(beta), 0, cos(beta)];
R_gamma = [cos(gamma), -sin(gamma), 0; sin(gamma), cos(gamma), 0; 0, 0, 1];

R_combined = R_alpha * R_beta * R_gamma;
end
