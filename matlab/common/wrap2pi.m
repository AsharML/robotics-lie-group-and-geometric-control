function y = wrap2pi(u)
%WRAP2PI Wrap angle(s) in radians to [0, 2*pi].
y = mod(u, 2 * pi);
idx = (y == 0) & (u > 0);
y(idx) = 2 * pi;
end
