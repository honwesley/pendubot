function r = run_case(kind, x0, T, d2, p, pt, c, useSwing)
%RUN_CASE  One closed-loop run in plain MATLAB.
%   kind: 'lqr', 'pid', 'fuzzy' or 'nmpc'.  d2: joint 2 pulse [N*m], on from 1.0 to 1.1 s.
%   p: parameters the controller believes.  pt: the true plant (use p if the same).
%   useSwing: true allows swing-up, false allows balance only. In balance-only runs the
%   motor switches off for good once link 1 passes 90 deg, which counts as a fall.
%   r.tFall is that time, or NaN if the arm did not fall.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

c.kind = kind;
mode = 0;  mem = zeros(c.nMem, 1);
if ~useSwing, mode = 1;  c.Vlose = Inf; end
h = p.Ts;  N = round(T/h);
r.t = (0:N)*h;  r.x = zeros(4, N+1);  r.x(:,1) = x0;
r.tau = zeros(1, N);  r.mode = zeros(1, N);  r.cpu = zeros(1, N);  r.tFall = NaN;
for k = 1:N
    x  = r.x(:,k);
    if ~useSwing && isnan(r.tFall) && cos(x(1)) < 0, r.tFall = r.t(k); end   % fell
    if isnan(r.tFall)
        t0 = tic;
        [tau, mode, mem] = hybrid_controller(x, mode, p, c, mem);
        r.cpu(k) = toc(t0);
    else
        tau = 0;                               % motor off after a fall
    end
    r.tau(k) = tau;  r.mode(k) = mode;
    on = r.t(k) > 1.0 - h/2 && r.t(k) < 1.1 - h/2;
    d  = [0; d2*on];
    k1 = pendubot_dynamics(x, tau, pt, d);
    k2 = pendubot_dynamics(x + h/2*k1, tau, pt, d);
    k3 = pendubot_dynamics(x + h/2*k2, tau, pt, d);
    k4 = pendubot_dynamics(x + h*k3, tau, pt, d);
    r.x(:,k+1) = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
end
