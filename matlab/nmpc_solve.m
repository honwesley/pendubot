function v = nmpc_solve(z, v, p, c)
%NMPC_SOLVE  Find the torque plan v that minimizes the predicted cost from z.
%   v: plan from the previous solve, used as the starting guess. One value per block.
%   Gauss-Newton with a line search, on the full nonlinear model. No toolbox needed.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

n  = c.nmpc;  nb = n.blocks;
W  = [v, zeros(nb,1)];                              % old plan, and plain LQR
[R, B] = nmpc_predict(z, W, p, c);
[J, i] = min(sum(R.^2, 1));
for it = 1:n.iters
    v = W(:,i);  r = R(:,i);  Jv = J;
    e = 1e-2*ones(nb,1);  e(B(:,i) + v >= 0) = -1e-2;          % step away from the active limit
    G = nmpc_predict(z, repmat(v, 1, nb) + diag(e), p, c);
    G = (G - repmat(r, 1, nb))./repmat(e.', size(G,1), 1);     % numerical Jacobian
    H = G.'*G;
    d = -(H + 1e-3*max(1e-6, trace(H)/nb)*eye(nb))\(G.'*r);
    W = repmat(v, 1, 5) + d*[1 0.5 0.25 0.1 0.03];             % line search
    W = max(-2*p.tauMax, min(2*p.tauMax, W));
    [R, B] = nmpc_predict(z, W, p, c);
    [J, i] = min(sum(R.^2, 1));
    if J >= Jv*(1 - 1e-6), return; end                         % no more improvement
end
v = W(:,i);
end
