%INIT_PENDUBOT  Paths and workspace variables the Simulink model needs.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
simdir = fileparts(mfilename('fullpath'));
addpath(simdir, fullfile(simdir, '..', 'matlab'));
p        = params();
x0       = p.x0_balance;   % initial state used by the model
tau_test = 0;              % constant motor torque command [N*m]
c        = controller_params(p);   % controller gains
d2       = 0;              % joint 2 pulse size [N*m], on from 1.0 to 1.1 s
