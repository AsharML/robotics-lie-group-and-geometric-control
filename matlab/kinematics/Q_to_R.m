function R = Q_to_R(q)
%Q_TO_R Convert unit quaternion q = [q0, q1, q2, q3] to rotation matrix R in SO(3).
q = q(:) / norm(q);
q0 = q(1);
qv = q(2:4);
R = eye(3) + 2 * q0 * skew(qv) + 2 * skew2(qv);
end
