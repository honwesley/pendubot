%TEST_CONTROLLERS_SIMULINK  Section 5: LQR, PID and fuzzy in the Simulink model.
% Needs pendubot_closed_loop.slx. Each run is compared with plain MATLAB.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

run(fullfile(fileparts(mfilename('fullpath')), 'init_pendubot.m'));
mdl = 'pendubot_closed_loop';
load_system(fullfile(simdir, [mdl '.slx']));
fprintf('Mass data: %s\n\n', p.massSource);

kinds  = {'lqr', 'pid', 'fuzzy'};
tests  = {'5 deg start', 'Pulse', 'Swing-up'};
starts = {p.x0_balance, p.x0_upright, p.x0_hang};
pulses = [0 0.05 0];                                      % joint 2 pulse [N*m]
T      = [5 5 10];
for j = 1:3
    for i = 1:3
        c.kind = kinds{i};  x0 = starts{j};  d2 = pulses(j);
        out = sim(mdl, 'StopTime', num2str(T(j)));
        xs  = squeeze(out.x_log.Data);
        if size(xs,2) ~= 4, xs = xs.'; end
        ref = run_case(kinds{i}, x0, T(j), d2, p, p, c, true);
        n   = size(xs,1);
        if j == 3, n = round(1/p.Ts); end                 % swing-up: compare the first 1 s only
        dmax = max(max(abs(xs(1:n,1:2) - ref.x(1:2,1:n).')))*180/pi;
        s = struct('t', ref.t, 'x', xs.', 'tau', out.tau_log.Data(:).', 'cpu', 0);
        m = run_metrics(s, 1.1*(d2 ~= 0));
        if dmax < 0.05 && ~isnan(m.settle), r = 'PASS'; else, r = 'FAIL'; end
        fprintf('%s  %-11s %-5s settles in %5.2f s, differs from MATLAB by %.3g deg (limit 0.05)\n', ...
            r, tests{j}, kinds{i}, m.recovery, dmax);
    end
end
c.kind = 'lqr';  x0 = p.x0_balance;  d2 = 0;              % back to the defaults
