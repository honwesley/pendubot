%TEST_LQR_SIMULINK  Section 4.3: the LQR balance and pulse tests in Simulink.
% Needs pendubot_closed_loop.slx. Saves ../results/lqr_simulink.png.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

run(fullfile(fileparts(mfilename('fullpath')), 'init_pendubot.m'));
mdl = 'pendubot_closed_loop';
load_system(fullfile(simdir, [mdl '.slx']));
fprintf('Mass data: %s\n\n', p.massSource);

names  = {'5 deg start', 'Pulse'};
starts = {p.x0_balance, p.x0_upright};
pulses = [0 0.05];                                        % joint 2 pulse [N*m]
fig = figure('Color', 'w');
for i = 1:2
    x0 = starts{i};  d2 = pulses(i);
    out = sim(mdl, 'StopTime', '5');
    xs  = squeeze(out.x_log.Data);
    if size(xs,2) ~= 4, xs = xs.'; end
    ref = run_lqr(x0, 5, d2, c.K, p);                     % same test in plain MATLAB
    dmax = max(max(abs(xs(:,1:2) - ref.x(1:2,:).')))*180/pi;
    s = struct('t', ref.t, 'x', xs.', 'tau', out.tau_log.Data(:).', 'cpu', 0);
    m = run_metrics(s, 1.1*(d2 ~= 0));
    if dmax < 0.05 && ~isnan(m.settle), r = 'PASS'; else, r = 'FAIL'; end
    fprintf('%s  %s: differs from MATLAB by %.3g deg (limit 0.05), recovers in %.2f s\n', ...
        r, names{i}, dmax, m.recovery);
    fprintf('      Peak %.2f / %.2f deg, peak torque %.2f N*m\n', m.peak1, m.peak2, m.tauPeak);
    subplot(2,1,i); plot(ref.t, xs(:,1:2)*180/pi, 'LineWidth', 1.5); grid on;
    ylabel('Angle [deg]'); legend('q1', 'q2'); title(['Simulink LQR: ' names{i}]);
end
xlabel('Time [s]');
x0 = p.x0_balance;  d2 = 0;                               % back to the defaults
print(fig, fullfile(simdir, '..', 'results', 'lqr_simulink.png'), '-dpng', '-r150');
