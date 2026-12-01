function [tau_1, tau_2, tau_3] = satellite_NLC(R, R_ref, a, K_p, K_v, omega)
%SATELLITE_NLC Geometric attitude PD controller on SO(3) (Chaturvedi et al., 2011).
e = eye(3);
err_sum = zeros(3, 1);

Kp_mat = diag(K_p(1:3));
Kv_mat = diag(K_v(1:3));

for i = 1:3
    err_sum = err_sum + cross(a(i) .* e(:,i), R_ref' * R * e(:,i));
end

Tau = -Kv_mat * omega(:) - Kp_mat * err_sum;
tau_1 = Tau(1);
tau_2 = Tau(2);
tau_3 = Tau(3);
end
