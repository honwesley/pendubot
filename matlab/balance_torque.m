function [tau, mem] = balance_torque(z, mem, p, c)
%BALANCE_TORQUE  Balance torque before the limit. z has wrapped angles.
% mem is one number of controller memory (PID integral).
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

switch c.kind
    case 'lqr'
        tau = -c.K*z;
    case 'pid'
        a1 = z(1);          w1 = z(3);             % link 1 angle and rate
        a2 = z(1) + z(2);   w2 = z(3) + z(4);      % link 2 ABSOLUTE angle and rate
        mem = max(-0.5, min(0.5, mem + a1*p.Ts));  % clamped integral (anti-windup)
        g = c.pid;
        tau = g.kp1*a1 + g.kd1*w1 + g.kp2*a2 + g.kd2*w2 + g.ki1*mem;
    case 'fuzzy'
        tau = fuzzy_torque(z, c);
    otherwise
        error('Unknown controller: %s', c.kind);
end
end
