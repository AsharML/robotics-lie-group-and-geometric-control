function E_abS = Sp_V_TwC(w_ab, r_ab, r_ab_d)
%SP_V_TWC Compute 6x1 spatial velocity twist from (w_ab, r_ab, r_ab_dot).
E_abS = [w_ab(:); -cross(w_ab(:), r_ab(:)) + r_ab_d(:)];
end
