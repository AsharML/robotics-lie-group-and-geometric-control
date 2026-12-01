function [T_sbf, J_sbS, J_sbB] = manipulator_poe_demo(L0, L1, L2, L3, q)
%MANIPULATOR_POE_DEMO 4-DoF PPPR SCARA-like Product-of-Exponentials kinematics.
%   [T_sbf, J_sbS, J_sbB] = MANIPULATOR_POE_DEMO(L0, L1, L2, L3, q) computes
%   the forward kinematics T_sb(q) in SE(3), spatial Jacobian J_sbS, and body
%   Jacobian J_sbB for joint vector q = [theta1, theta2, theta3, theta4]
%   (extracted cleanly from Final.m Q4-Q5). Supports numeric or symbolic inputs.

if nargin == 0
    L0 = 1.0; L1 = 0.5; L2 = 0.5; L3 = 0.2;
    q = [0.2, 0.1, 0.05, pi/6];
end

theta1 = q(1); theta2 = q(2); theta3 = q(3); theta4 = q(4);

R_sb = [0, 1, 0; 1, 0, 0; 0, 0, -1];
r_sb = [L2; L1; L0 - L3];
T_sb0 = [R_sb, r_sb; 0, 0, 0, 1];

% Screw axes in spatial frame at zero configuration
E1 = [zeros(3, 1); 0; 1; 0];                     % Prismatic along +y
E2 = [zeros(3, 1); 1; 0; 0];                     % Prismatic along +x
E3 = [zeros(3, 1); 0; 0; -1];                    % Prismatic along -z
a4 = [0; 0; -1];
p4 = [L2; L1; 0];
E4 = [a4; -cross(a4, p4)];                       % Revolute about -z at (L2, L1, 0)

Ex1 = Twist_to_Pose(E1, theta1, 1);
Ex2 = Twist_to_Pose(E2, theta2, 2);
Ex3 = Twist_to_Pose(E3, theta3, 3);
Ex4 = Twist_to_Pose(E4, theta4, 4);

T_sbf = Ex1 * Ex2 * Ex3 * Ex4 * T_sb0;

% Spatial Jacobian J_sbS (Prismatic 2 and 3 directions are unchanged; Revolute 4 shifts by [theta2; theta1; 0])
p4_cur = [L2 + theta2; L1 + theta1; 0];
E4_cur = [a4; -cross(a4, p4_cur)];
J_sbS = [E1, E2, E3, E4_cur];

% Body Jacobian via inverse Adjoint
R_cur = T_sbf(1:3, 1:3);
p_cur = T_sbf(1:3, 4);
T_inv = [R_cur', -R_cur' * p_cur; 0, 0, 0, 1];
J_sbB = Adj(T_inv) * J_sbS;
end
