function R_combined = euler_R_ZYX(phi, theta, psi, ang)
%EULER_R_ZYX Convert ZYX Euler angles (roll phi, pitch theta, yaw psi) to SO(3).
%   R_combined = EULER_R_ZYX(phi, theta, psi, ang) returns Rz(psi)*Ry(theta)*Rx(phi).
%   Pass ang = 'd' (or 'deg') for degrees or 'r' (default) for radians.
if nargin >= 4 && any(strcmpi(ang, {'d', 'deg', 'degree', 'degrees'}))
    psi = psi * pi / 180;
    theta = theta * pi / 180;
    phi = phi * pi / 180;
end

R_phi = [1, 0, 0; 0, cos(phi), -sin(phi); 0, sin(phi), cos(phi)];
R_theta = [cos(theta), 0, sin(theta); 0, 1, 0; -sin(theta), 0, cos(theta)];
R_psi = [cos(psi), -sin(psi), 0; sin(psi), cos(psi), 0; 0, 0, 1];

R_combined = R_psi * R_theta * R_phi;
end
