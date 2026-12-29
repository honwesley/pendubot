function p = params_tuned()
%PARAMS_TUNED  params() plus the elbow friction used for the tuned controllers, section 18.1.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

p = params();
p.b2 = 0.0014;   % ASSUMPTION: elbow viscous friction [N*m*s/rad]. The number is the one identified for a
                 % different, real Pendubot (UCSC hybrid control paper), which gives no units.
end
