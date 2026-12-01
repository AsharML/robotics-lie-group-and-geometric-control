function d = angdif(theta_ref, theta)
%ANGDIF Shortest signed angular difference from theta to theta_ref on S^1.
%   d = ANGDIF(theta_ref, theta) returns d in [-pi, pi).
d = theta_ref - theta;
d = mod(d + pi, 2 * pi) - pi;
end
