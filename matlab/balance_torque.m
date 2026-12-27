function [tau, mem] = balance_torque(z, mem, p, c)
%BALANCE_TORQUE  Balance torque before the limit. z has wrapped angles.
% mem is controller memory, c.nMem-by-1: PID integral, NMPC plan, NMPC countdown.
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
        mem(1) = max(-0.5, min(0.5, mem(1) + a1*p.Ts));   % clamped integral (anti-windup)
        g = c.pid;
        tau = g.kp1*a1 + g.kd1*w1 + g.kp2*a2 + g.kd2*w2 + g.ki1*mem(1);
    case 'fuzzy'
        tau = fuzzy_torque(z, c);
    case 'nmpc'
        if mem(end) <= 0                           % time for a new plan
            mem(2:end-1) = nmpc_solve(z, mem(2:end-1), p, c);
            mem(end) = round(c.nmpc.Ts/p.Ts);
        end
        mem(end) = mem(end) - 1;
        tau = max(-p.tauMax, min(p.tauMax, -c.K*z)) + mem(2);   % first block of the plan
    otherwise
        error('Unknown controller: %s', c.kind);
end
end
