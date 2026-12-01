function ex = Matexp(w, theta)
%MATEXP Matrix exponential on SO(3) via Rodrigues' formula.
%   ex = MATEXP(w, theta) computes exp(skew(w)*theta) for unit axis w.
ex = eye(3) + skew(w) * sin(theta) + skew2(w) * (1 - cos(theta));
end
