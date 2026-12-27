function r = run_lqr(x0, T, d2, K, p)
%RUN_LQR  Balance-only LQR run in plain MATLAB, with the torque limit.
%   d2: joint 2 pulse [N*m], on from 1.0 to 1.1 s. Use 0 for none.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

h = p.Ts;  N = round(T/h);
r.t = (0:N)*h;  r.x = zeros(4, N+1);  r.x(:,1) = x0;
r.tau = zeros(1, N);  r.cpu = zeros(1, N);
for k = 1:N
    x   = r.x(:,k);
    z   = [atan2(sin(x(1:2)), cos(x(1:2))); x(3:4)];
    tau = max(-p.tauMax, min(p.tauMax, -K*z));
    r.tau(k) = tau;
    on  = r.t(k) > 1.0 - h/2 && r.t(k) < 1.1 - h/2;
    d   = [0; d2*on];
    k1 = pendubot_dynamics(x, tau, p, d);
    k2 = pendubot_dynamics(x + h/2*k1, tau, p, d);
    k3 = pendubot_dynamics(x + h/2*k2, tau, p, d);
    k4 = pendubot_dynamics(x + h*k3, tau, p, d);
    r.x(:,k+1) = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
end
