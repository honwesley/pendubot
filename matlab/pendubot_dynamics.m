function xdot = pendubot_dynamics(x, tau, p, taud)
%PENDUBOT_DYNAMICS  Nonlinear Pendubot state derivative (SI units).
%   xdot = pendubot_dynamics(x, tau, p)        no disturbance
%   xdot = pendubot_dynamics(x, tau, p, taud)  taud = [d1; d2] joint disturbance [N*m]
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1  absolute angle of link 1 from vertically UP          [rad]
%   q2  angle of link 2 RELATIVE to link 1                   [rad]
%   Positive angles rotate from up (+y) toward +x (clockwise as drawn).
%   x = [q1; q2; q1dot; q2dot],  tau = motor torque, joint 1 only.
%   Upright: x = [0;0;0;0].  Hanging: x = [pi;0;0;0].
%
% Solves M(q)*qdd + C(q,qd)*qd + G(q) + F*qd = [tau; 0] + taud.
% See docs/derivation.md. p comes from params().
% tau is NOT limited here. Apply p.tauMax before calling this function.

if nargin < 4
    taud = [0; 0];
end

q1  = x(1);
q2  = x(2);
q1d = x(3);
q2d = x(4);

s2  = sin(q2);
c2  = cos(q2);
s12 = sin(q1 + q2);

% Inertia matrix
M = [p.a + p.d + 2*p.h*c2,  p.d + p.h*c2;
     p.d + p.h*c2,          p.d];

% Everything else moved to the right-hand side
w1 = tau + taud(1) + p.h*s2*(2*q1d*q2d + q2d^2) + p.p*sin(q1) + p.s*s12 - p.b1*q1d;
w2 = taud(2) - p.h*s2*q1d^2 + p.s*s12 - p.b2*q2d;

qdd = M \ [w1; w2];

xdot = [q1d; q2d; qdd(1); qdd(2)];
end
