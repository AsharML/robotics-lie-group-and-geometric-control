function [theta, phi, psi] = R_to_EulAng(R)
%R_TO_EULANG Alternate branch of ZYX Euler angle extraction from R in SO(3).
%   [theta, phi, psi] = R_TO_EULANG(R) returns the second solution
%   (|theta| > pi/2) of R = Rz(psi)*Ry(theta)*Rx(phi). Note the output
%   order (theta first). For the principal branch use euler_angles or R2e.
if R(3,1) >= 0
    theta = pi + asin(min(max(R(3,1), -1), 1));
else
    theta = -pi + asin(min(max(R(3,1), -1), 1));
end
phi = atan2(-R(3,2), -R(3,3));
psi = atan2(-R(2,1), -R(1,1));
end
