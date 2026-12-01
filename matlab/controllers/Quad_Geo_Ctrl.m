function [f_d, tau] = Quad_Geo_Ctrl(kP, kV, kR, kW, p_ref, p, v, m, R, t, psi_ref, w)
%QUAD_GEO_CTRL Geometric tracking controller on SE(3) for quadrotor UAV (Lee et al., 2010).
g = 9.81;

p_ref_d = [ (2 * pi / 5) * cos(pi * t / 5);
            (pi / 5) * cos(2 * pi * t / 5);
           -(pi / 5) * cos(pi * t / 5)];

p_ref_d2 = [-(2 / 25) * (pi^2) * sin(pi * t / 5);
            -(2 / 25) * (pi^2) * sin(2 * pi * t / 5);
             (1 / 25) * (pi^2) * sin(pi * t / 5)];

e3 = [0; 0; 1];

z = kP * (p_ref(:) - p(:)) + kV * (p_ref_d - v(:)) + m * p_ref_d2 - m * g * e3;
f_d = dot(z, R * e3);

v3 = -z / norm(z);
v_A = [cos(psi_ref); sin(psi_ref); 0];
v_B = [-sin(psi_ref); cos(psi_ref); 0];

c1 = cross(v3, v_A);
c2 = cross(v_B, v3);

if norm(c1) > norm(c2)
    v2 = c1 / norm(c1);
    v1 = cross(v2, v3);
else
    v1 = c2 / norm(c2);
    v2 = cross(v3, v1);
end

w_ref = zeros(3, 1);
w_ref_d = zeros(3, 1);
R_ref = [v1, v2, v3];

e_R = 0.5 * skew_inv(R' * R_ref - R_ref' * R);
e_W = R' * R_ref * w_ref - w(:);

I = [0.0202, 0,      0.004;
     0,      0.0207, 0;
     0.004,  0,      0.0356];

tau1 = kR * e_R' + kW * e_W + cross(w(:), I * w(:)) + ...
    I * (R' * R_ref * w_ref_d - skew(w(:)) * R' * R_ref * w_ref);
tau = tau1';
end
