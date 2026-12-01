function [theta, phi, psi] = R_to_EulAng(R)
%R_TO_EULANG Alternate branch of ZYX Euler angle extraction from R in SO(3).
if R(3,1) >= 0
    theta = pi + asin(min(max(R(3,1), -1), 1));
else
    theta = -pi + asin(min(max(R(3,1), -1), 1));
end
phi = atan2(-R(3,2), -R(3,3));
psi = atan2(-R(2,1), -R(1,1));
end
