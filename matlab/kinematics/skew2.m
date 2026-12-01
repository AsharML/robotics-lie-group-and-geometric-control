function A = skew2(v)
%SKEW2 Compute the square of the skew-symmetric matrix of a 3-vector.
S = skew(v);
A = S * S;
end
