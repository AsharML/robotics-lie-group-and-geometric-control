function eul = R2e(R)
%R2E Convert rotation matrix R in SO(3) to roll-pitch-yaw vector [phi; theta; psi].
theta = -asin(min(max(R(3,1), -1), 1));
phi = atan2(R(3,2) * cos(theta), R(3,3) * cos(theta));
psi = atan2(R(2,1) * cos(theta), R(1,1) * cos(theta));
eul = [phi; theta; psi];
end
