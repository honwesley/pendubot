function [tau, mode, mem] = rl_controller(x, mode, p, c, mem)
%RL_CONTROLLER  The trained network in the form run_case_real_rl.m expects.
%   c.net comes from load_network(). A new torque every 10 ms, held in between, as in training.
%   mem = [control steps until the next update; torque being held].  mode is not used.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
if mem(1) <= 0
    mem = [round(0.01/p.Ts); max(-p.tauMax, min(p.tauMax, rl_torque(x, c.net)))];
end
mem(1) = mem(1) - 1;
tau = mem(2);
end
