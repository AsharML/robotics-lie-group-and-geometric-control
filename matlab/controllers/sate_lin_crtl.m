function [tau_1, tau_2, tau_3] = sate_lin_crtl(angles, ref_angles, angular_rate, prop_gain, diff_gain)
%SATE_LIN_CRTL Linear Euler-angle PD attitude controller for rigid satellite.
tau_1 = prop_gain(1) * (ref_angles(1) - angles(1)) - diff_gain(1) * angular_rate(1);
tau_2 = prop_gain(2) * (ref_angles(2) - angles(2)) - diff_gain(2) * angular_rate(2);
tau_3 = prop_gain(3) * (ref_angles(3) - angles(3)) - diff_gain(3) * angular_rate(3);
end
