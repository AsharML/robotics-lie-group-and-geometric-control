function E_abB = Body_V_TwC(w_ab, r_ab_d, R_ab)
%BODY_V_TWC Compute 6x1 body velocity twist from (w_ab, r_ab_dot, R_ab).
E_abB = [w_ab(:); R_ab' * r_ab_d(:)];
end
