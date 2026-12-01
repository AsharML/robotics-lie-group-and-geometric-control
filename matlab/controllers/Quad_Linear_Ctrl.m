function [f_d, tau_r, tau_p, tau_y] = Quad_Linear_Ctrl(kRp, kRd, kPp, kPd, kphiP, kphiD, kThetaP, kThetaD, kYp, kYd, kDp, kDd, P, V, ang, ref, ang_dot, m)
%QUAD_LINEAR_CTRL Cascaded linear PD position/attitude controller (Corke, 2017).
phi = ang(1);   theta = ang(2);   psi = ang(3);
pN = P(1);      pE = P(2);        pD = P(3);
vN = V(1);      vE = V(2);        vD = V(3);
phi_dot = ang_dot(1); theta_dot = ang_dot(2); psi_dot = ang_dot(3);

pN_ref = ref(1); pE_ref = ref(2); pD_ref = ref(3); psi_ref = ref(4);

R_psi = [-sin(psi), cos(psi);
          cos(psi), sin(psi)];

lat_lon = R_psi * [pN; pE];
lat_lon_ref = R_psi * [pN_ref; pE_ref];
v_lat_lon = R_psi * [vN; vE];

phi_ref = kphiP * (lat_lon_ref(1) - lat_lon(1)) - kphiD * v_lat_lon(1);
theta_ref = -kThetaP * (lat_lon_ref(2) - lat_lon(2)) + kThetaD * v_lat_lon(2);

tau_r = kRp * (phi_ref - phi) - kRd * phi_dot;
tau_p = kPp * (theta_ref - theta) - kPd * theta_dot;
tau_y = kYp * angdif(psi_ref, psi) - kYd * psi_dot;

g = 9.81;
f_d = kDp * (pD_ref - pD) - kDd * vD - m * g;
end
