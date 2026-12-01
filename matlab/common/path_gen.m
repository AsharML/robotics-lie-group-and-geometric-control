function [pN_ref, pE_ref, pD_ref, psi_ref] = path_gen(l_M, l_m, h, t_c, t)
%PATH_GEN Parametric 3D figure-8 reference trajectory and tangent yaw in NED.
pN_ref = l_M * sin(2 * pi * t / t_c);
pE_ref = (l_m / 2) * sin(4 * pi * t / t_c);
pD_ref = (-h / 2) * sin(2 * pi * t / t_c) - 2;

pN_d = l_M * (2 * pi / t_c) * cos(2 * pi * t / t_c);
pE_d = (l_m / 2) * (4 * pi / t_c) * cos(4 * pi * t / t_c);
psi_ref = atan2(pE_d, pN_d);
end
