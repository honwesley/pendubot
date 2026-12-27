function E = pendubot_energy(x, p)
%PENDUBOT_ENERGY  Total mechanical energy [J], zero potential at the motor shaft.
%   x is 4-by-N, one state per column. E is 1-by-N.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: E = p.Etop.  Hanging: E = -p.Etop.

c2 = cos(x(2,:));
T  = 0.5*(p.a + p.d + 2*p.h*c2).*x(3,:).^2 ...
   + (p.d + p.h*c2).*x(3,:).*x(4,:) ...
   + 0.5*p.d*x(4,:).^2;
V  = p.p*cos(x(1,:)) + p.s*cos(x(1,:) + x(2,:));
E  = T + V;
end
