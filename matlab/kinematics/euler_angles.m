function [phi, theta, psi, R_combined] = euler_angles(R)
%EULER_ANGLES Extract ZYX Euler angles (roll phi, pitch theta, yaw psi) from R.
%   [phi, theta, psi, R_combined] = EULER_ANGLES(R) extracts angles matching
%   R = Rz(psi)*Ry(theta)*Rx(phi) and reconstructs R_combined.
phi = atan2(R(3,2), R(3,3));
theta = atan2(-R(3,1), sqrt(R(3,2)^2 + R(3,3)^2));
psi = atan2(R(2,1), R(1,1));

R_combined = euler_R_ZYX(phi, theta, psi, 'r');
end
