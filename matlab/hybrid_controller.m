function [tau, mode, mem] = hybrid_controller(x, mode, p, c, mem)
%HYBRID_CONTROLLER  Swing-up plus capture logic. mode: 0 = swing-up, 1 = balance.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Call once per control step. Pass the returned mode and mem back in on the next step.
% mem is controller memory (see balance_torque). c.kind picks the balance controller.

if nargin < 5 || numel(mem) ~= c.nMem, mem = zeros(c.nMem, 1); end

wrap = @(a) atan2(sin(a), cos(a));
z = [wrap(x(1)); wrap(x(2)); x(3); x(4)];   % error from the nearest upright
V = z.'*c.P*z;                              % LQR cost-to-go, small near upright

if mode == 0 && V < c.Vcatch && can_balance(z, p, c)   % close, and it would hold
    mode = 1;  mem = zeros(c.nMem, 1);
elseif mode == 1 && V > c.Vlose
    mode = 0;
end

if mode == 1
    [tau, mem] = balance_torque(z, mem, p, c);
else
    tau = swingup_control(x, p, c);
end
tau = max(-p.tauMax, min(p.tauMax, tau));
end
