function [nGood, nUp, time] = count_real_starts(kind, X, T, p, pt, c, useSwing, opt)
%COUNT_REAL_STARTS  Run many starts with run_case_real and count how many worked.
%   X: one start per column. Other inputs are the same as in run_case_real.
%   nGood: starts that stayed within 2 deg of upright for at least the last 0.5 s.
%   nUp:   starts with both angles within 20 deg of upright for the last 0.5 s. A run can
%          stay up and still wobble by more than 2 deg. The 20 deg is a test choice.
%   time:  time to stay within 2 deg [s], NaN if it did not.
%   Noise uses the start number as the seed, so every controller gets the same noise.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

n = size(X, 2);
time = NaN(1, n);  up = false(1, n);
for k = 1:n
    if isfield(opt, 'noiseStd') && opt.noiseStd > 0, rng(k); end
    r = run_case_real(kind, X(:,k), T, 0, p, pt, c, useSwing, opt);
    m = run_metrics(r, 0);                                  % judged on the true angles
    if m.settle <= T - 0.5, time(k) = m.settle; end
    q = r.x(1:2, r.t >= T - 0.5 - p.Ts/2);
    up(k) = all(all(abs(atan2(sin(q), cos(q))) <= 20*pi/180));
end
nGood = sum(~isnan(time));  nUp = sum(up);
end
