function omega = NLC_w(k_w, alpha, k_v, beta)
%NLC_W Nonlinear kinematic car angular velocity law (Aicardi et al., 1995).
if abs(alpha) < 1e-9
    sinc_cos = 1.0;
else
    sinc_cos = (sin(alpha) * cos(alpha)) / alpha;
end
omega = k_w * alpha + k_v * sinc_cos * (alpha + beta);
end
