function T = Twist_to_Pose(omega, v, varargin)
%TWIST_TO_POSE Matrix exponential on SE(3) mapping a twist/screw to pose T.
%   T = TWIST_TO_POSE(omega, v) computes expm([skew(omega), v; 0 0 0 0]).
%   T = TWIST_TO_POSE(S, theta, ~) computes expm([skew(w), v_bar; 0 0 0 0]*theta)
%   for a 6x1 screw vector S = [w; v_bar] and scalar/symbolic angle theta.
%   T = TWIST_TO_POSE(S, theta) does the same when S is 6x1 and theta scalar.
%   The optional third argument is ignored (kept for backward compatibility).

if nargin < 3 && ~(numel(omega) == 6 && isscalar(v))
    w_vec = omega(:);
    v_vec = v(:);
    if isnumeric(w_vec) && norm(w_vec) < 1e-12
        T = [eye(3), v_vec; 0, 0, 0, 1];
        return;
    end
    theta = norm(w_vec);
    w = w_vec / theta;
    v_bar = v_vec / theta;
else
    S = omega(:);
    w = S(1:3);
    v_bar = S(4:6);
    theta = v;
    if isnumeric(w) && norm(w) < 1e-12
        T = [eye(3), v_bar * theta; 0, 0, 0, 1];
        return;
    end
end

S_exp = Matexp(w, theta);
G = eye(3) * theta + skew(w) * (1 - cos(theta)) + skew2(w) * (theta - sin(theta));
T = [S_exp, G * v_bar; 0, 0, 0, 1];
end
