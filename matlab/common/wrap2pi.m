function y = wrap2pi(u)
%WRAP2PI Wrap angle(s) in radians to [0, 2*pi].
%   Note: unlike MATLAB's wrapToPi (range [-pi, pi]), this maps to [0, 2*pi]
%   and keeps positive multiples of 2*pi at 2*pi. Use angdif for signed errors.
y = mod(u, 2 * pi);
idx = (y == 0) & (u > 0);
y(idx) = 2 * pi;
end
