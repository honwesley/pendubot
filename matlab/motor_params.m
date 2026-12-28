function m = motor_params()
% MOTOR_PARAMS Simplified motor electrical parameters.
% Source: project handoff motor datasheet values.
% Equivalent electrical model; not hardware validated.

m.R = 0.42;
m.L = 1.03e-3;
m.kt = 0.320;
m.ke = 0.210;
m.Vmax = 24;

end