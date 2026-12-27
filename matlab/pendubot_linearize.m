function [A, B] = pendubot_linearize(p)
%PENDUBOT_LINEARIZE  Linear model about upright: dxdot = A*dx + B*dtau.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% From pendubot-state-space.pdf, eqs. 12 to 15.

M0 = [p.a + p.d + 2*p.h, p.d + p.h; p.d + p.h, p.d];   % inertia at upright
Kg = [p.p + p.s, p.s; p.s, p.s];                       % gravity stiffness, destabilizing
F  = diag([p.b1, p.b2]);                               % viscous friction
A  = [zeros(2), eye(2); M0\Kg, -(M0\F)];
B  = [0; 0; M0\[1; 0]];
end
