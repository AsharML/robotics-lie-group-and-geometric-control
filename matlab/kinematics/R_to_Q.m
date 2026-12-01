function q = R_to_Q(R)
%R_TO_Q Convert rotation matrix R in SO(3) to unit quaternion [q0, q1, q2, q3].
%   Uses Shepperd's method to avoid numerical singularities near theta = pi.
R11 = R(1,1); R12 = R(1,2); R13 = R(1,3);
R21 = R(2,1); R22 = R(2,2); R23 = R(2,3);
R31 = R(3,1); R32 = R(3,2); R33 = R(3,3);

tr = R11 + R22 + R33;
[~, idx] = max([tr, R11, R22, R33]);

switch idx
    case 1
        s = 2 * sqrt(max(1 + tr, 0));
        q0 = 0.25 * s;
        q1 = (R32 - R23) / s;
        q2 = (R13 - R31) / s;
        q3 = (R21 - R12) / s;
    case 2
        s = 2 * sqrt(max(1 + R11 - R22 - R33, 0));
        q0 = (R32 - R23) / s;
        q1 = 0.25 * s;
        q2 = (R12 + R21) / s;
        q3 = (R13 + R31) / s;
    case 3
        s = 2 * sqrt(max(1 + R22 - R11 - R33, 0));
        q0 = (R13 - R31) / s;
        q1 = (R12 + R21) / s;
        q2 = 0.25 * s;
        q3 = (R23 + R32) / s;
    otherwise
        s = 2 * sqrt(max(1 + R33 - R11 - R22, 0));
        q0 = (R21 - R12) / s;
        q1 = (R13 + R31) / s;
        q2 = (R23 + R32) / s;
        q3 = 0.25 * s;
end

q = [q0, q1, q2, q3];
q = q / norm(q);
if q(1) < 0
    q = -q;
end
end
