function [i_next, tau, V] = motor_step(i, tau_cmd, q1dot, h, m)
% MOTOR_STEP Simulate one motor electrical time step.
%
% q1: absolute angle from vertically UP.
% q1dot: motor shaft angular velocity (rad/s).
%
% i: current at beginning of time step (A).
% tau_cmd: requested motor torque (Nm).
% h: simulation time step (s).

% Convert desired torque into desired current.
i_ref = tau_cmd / m.kt;

% Limit requested motor current.
i_ref = max(-m.Imax, min(m.Imax, i_ref));

% Approximate voltage required for desired current.
V = m.R*i_ref + m.ke*q1dot;

% Apply voltage saturation.
V = max(-m.Vmax, min(m.Vmax, V));

% Steady-state current at this voltage and speed.
i_ss = (V - m.ke*q1dot) / m.R;

% Motor electrical time constant.
Te = m.L / m.R;

% Exact current update assuming constant speed and voltage.
a = exp(-h/Te);

i_next = i_ss + (i - i_ss)*a;

% Average current over the simulation time step.
i_avg = i_ss + (i - i_ss)*(Te/h)*(1-a);

% Actual average motor torque.
tau = m.kt*i_avg;

end