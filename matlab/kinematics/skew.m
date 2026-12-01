function A = skew(v)
%SKEW Map a 3-vector to its 3x3 skew-symmetric matrix in so(3).
%   A = SKEW(v) returns [0 -v3 v2; v3 0 -v1; -v2 v1 0].
v1 = v(1);
v2 = v(2);
v3 = v(3);

A = [  0, -v3,  v2;
      v3,   0, -v1;
     -v2,  v1,   0];
end
