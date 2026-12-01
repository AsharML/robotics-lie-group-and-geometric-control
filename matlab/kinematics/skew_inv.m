function a = skew_inv(S)
%SKEW_INV Vee operator mapping a 3x3 skew-symmetric matrix in so(3) to R^3.
%   a = SKEW_INV(S) returns a 1x3 row vector [S(3,2), S(1,3), S(2,1)].
a = [-S(2,3), S(1,3), -S(1,2)];
end
