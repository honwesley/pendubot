%CHECK_CONTROLLERS  Section 5: LQR, PID and fuzzy on the same three tests.
% Run from the matlab folder. Saves three PNGs in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Start angle, pulse size, run lengths and the 2 deg band are test choices.

p = params();  c = controller_params(p);
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
kinds  = {'lqr', 'pid', 'fuzzy'};
tests  = {'5 deg start', 'Pulse', 'Swing-up'};
files  = {'controllers_balance.png', 'controllers_pulse.png', 'controllers_swingup.png'};
x0s    = {p.x0_balance, p.x0_upright, p.x0_hang};
T      = [5 5 10];
d2s    = [0 0.05 0];                               % joint 2 pulse [N*m]
fprintf('Mass data: %s\n', p.massSource);

for j = 1:3
    fprintf('\n%s\n', tests{j});
    fprintf('      %-6s %9s %18s %10s %10s\n', '', 'Settle', 'Peak q1 / q2', 'Peak tau', 'RMS tau');
    fig = figure('Color', 'w');
    for i = 1:3
        r = run_case(kinds{i}, x0s{j}, T(j), d2s(j), p, p, c, j == 3);
        m = run_metrics(r, 1.1*(d2s(j) ~= 0));     % pulse: time counted from its end
        if isnan(m.recovery), v = 'FAIL'; else, v = 'PASS'; end
        fprintf('%s  %-6s %7.2f s %7.2f /%7.2f deg %6.2f N*m %6.3f N*m\n', ...
            v, kinds{i}, m.recovery, m.peak1, m.peak2, m.tauPeak, m.tauRms);
        ang = atan2(sin(r.x(1:2,:)), cos(r.x(1:2,:)))*180/pi;
        subplot(3,1,1); hold on; plot(r.t, ang(1,:), '.', 'MarkerSize', 4);
        subplot(3,1,2); hold on; plot(r.t, ang(2,:), '.', 'MarkerSize', 4);
        subplot(3,1,3); hold on; plot(r.t(1:end-1), r.tau, 'LineWidth', 1);
    end
    subplot(3,1,1); grid on; ylabel('q1 [deg]'); title(tests{j}); legend('LQR', 'PID', 'Fuzzy');
    subplot(3,1,2); grid on; ylabel('q2 [deg]');
    subplot(3,1,3); grid on; ylabel('Torque [N m]'); xlabel('Time [s]');
    print(fig, fullfile(outdir, files{j}), '-dpng', '-r150');
end
