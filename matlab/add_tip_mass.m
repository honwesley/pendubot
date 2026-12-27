function pt = add_tip_mass(p, m)
%ADD_TIP_MASS  Plant parameters with a point mass m [kg] at the tip of link 2.
%   Use the result as the true plant (pt in run_case). The controller keeps p.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

pt = p;                          % only the derived constants change, the dynamics use nothing else
pt.a = p.a + m*p.l1^2;
pt.d = p.d + m*p.l2^2;
pt.h = p.h + m*p.l1*p.l2;
pt.p = p.p + m*p.l1*p.g;
pt.s = p.s + m*p.l2*p.g;
pt.Etop = pt.p + pt.s;
end
