function q = vary_params(p, s)
%VARY_PARAMS  A true arm whose parameters differ from what the controller believes.
%   p: parameters from params().
%   s: nine multipliers for l1 l2 m1 m2 r1 r2 I1 I2 and friction, 1 means unchanged.
%   The friction multiplier changes b1 and b2 together.
%   q: changed parameters, with the combined values recalculated as in params.m.
%   Returns [] if a center of mass would lie beyond the end of its link.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

names = {'l1', 'l2', 'm1', 'm2', 'r1', 'r2', 'I1', 'I2', 'b1'};
q = p;
for i = 1:9
    q.(names{i}) = p.(names{i})*s(i);
end
q.b2 = p.b2*s(9);
if q.r1 > q.l1 || q.r2 > q.l2 || any(s <= 0), q = []; return; end

q.a = q.I1 + q.m1*q.r1^2 + q.m2*q.l1^2;                     % same formulas as params.m
q.d = q.I2 + q.m2*q.r2^2;
q.h = q.m2*q.l1*q.r2;
q.p = (q.m1*q.r1 + q.m2*q.l1)*q.g;
q.s = q.m2*q.r2*q.g;
q.Etop = q.p + q.s;
end
