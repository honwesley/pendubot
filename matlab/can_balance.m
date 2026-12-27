function ok = can_balance(z, p, c)
%CAN_BALANCE  Would the chosen controller (c.kind) balance from here? Simulates c.Tpredict seconds ahead.
%   z = [q1; q2; q1dot; q2dot] with both angles wrapped to [-pi, pi].
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% ok is true if the cost-to-go V stays below c.Vlose and ends lower than it
% started, with the torque limit applied. V is the LQR cost-to-go for every c.kind.

h  = 0.002;                                   % prediction step [s]
V0 = z.'*c.P*z;
x  = z;
ok = true;
mem = zeros(c.nMem, 1);                       % controller memory during the prediction
if strcmp(c.kind, 'nmpc'), c.kind = 'lqr'; end   % NMPC would be too slow here, and LQR is its fallback
for k = 1:round(c.Tpredict/h)
    e = [atan2(sin(x(1:2)), cos(x(1:2))); x(3:4)];
    if e.'*c.P*e > c.Vlose
        ok = false;
        return
    end
    [tau, mem] = balance_torque(e, mem, p, c);
    tau = max(-p.tauMax, min(p.tauMax, tau));
    k1 = pendubot_dynamics(x, tau, p);
    k2 = pendubot_dynamics(x + h/2*k1, tau, p);
    k3 = pendubot_dynamics(x + h/2*k2, tau, p);
    k4 = pendubot_dynamics(x + h*k3, tau, p);
    x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
e  = [atan2(sin(x(1:2)), cos(x(1:2))); x(3:4)];
ok = e.'*c.P*e <= V0;
end
