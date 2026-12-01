function [phi_dot, theta_dot, psi_dot] = ang_derivative(phi, theta, omega)
%ANG_DERIVATIVE Map body angular velocity omega to ZYX Euler angle rates.
M = [1, sin(phi) * tan(theta), cos(phi) * tan(theta);
     0, cos(phi),              -sin(phi);
     0, sin(phi) * sec(theta), cos(phi) * sec(theta)];

derivative = M * omega(:);
phi_dot = derivative(1);
theta_dot = derivative(2);
psi_dot = derivative(3);
end
