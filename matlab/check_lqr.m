%CHECK_LQR  Section 4: linear model, Q and R comparison, balance and pulse tests.
% Run from the matlab folder. Saves two PNGs in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Start angle, pulse size and the 2 deg band are test choices.

p = params();  c = controller_params(p);
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
fprintf('Mass data: %s\n\n', p.massSource);

% --- 4.1 Linear model ---
[A, B] = pendubot_linearize(p);
An = zeros(4);  e = 1e-6;                      % numerical derivative of the full model
for i = 1:4
    dx = zeros(4,1);  dx(i) = e;
    An(:,i) = (pendubot_dynamics(dx, 0, p) - pendubot_dynamics(-dx, 0, p))/(2*e);
end
Bn = (pendubot_dynamics(zeros(4,1), e, p) - pendubot_dynamics(zeros(4,1), -e, p))/(2*e);
report('Linear model vs numerical derivative', max(max(abs([A B] - [An Bn]))), 1e-4);
report('Controllable (0 = rank 4)', 4 - rank([B, A*B, A^2*B, A^3*B]), 0.5);
report('Slowest closed-loop eigenvalue, real part', max(real(eig(A - B*c.K))), 0);
fprintf('      Open-loop eigenvalues:   %s\n', num2str(sort(real(eig(A))).', '%9.3f'));
fprintf('      Closed-loop, real parts: %s\n', num2str(sort(real(eig(A - B*c.K))).', '%9.3f'));
fprintf('      K = [%s]\n\n', num2str(c.K, '%9.3f'));

% --- 4.2 Compare Q and R choices ---
names = {'Current', 'Less torque', 'More torque', 'Tighter angles', 'More damping'};
Qs = {[10 40 1 1], [10 40 1 1], [10 40 1 1], [40 160 1 1], [10 40 4 4]};
Rs = [2 8 0.5 2 2];
fprintf('%-15s %8s %9s %9s %9s %10s\n', 'Choice', 'Settle', 'Peak q1', 'Pulse q2', 'RMS tau', 'Max start');
for i = 1:numel(Rs)
    K  = lqr(A, B, diag(Qs{i}), Rs(i));
    m1 = run_metrics(run_lqr(p.x0_balance, 5, 0, K, p), 0);
    m2 = run_metrics(run_lqr(p.x0_upright, 5, 0.05, K, p), 1.1);
    lim = 0;                                   % largest link 1 start that settles, 1 deg steps
    for a = 15:45
        m = run_metrics(run_lqr([a*pi/180; 0; 0; 0], 4, 0, K, p), 0);
        if isnan(m.settle), break; end
        lim = a;
    end
    fprintf('%-15s %6.2f s %5.2f deg %5.2f deg %5.3f N*m %6d deg\n', ...
        names{i}, m1.settle, m1.peak1, m2.peak2, m1.tauRms, lim);
end

% --- 4.3 Balance and pulse tests with the gain in controller_params ---
fprintf('\n');
r1 = run_lqr(p.x0_balance, 5, 0, c.K, p);      m1 = run_metrics(r1, 0);
r2 = run_lqr(p.x0_upright, 5, 0.05, c.K, p);   m2 = run_metrics(r2, 1.1);
report('5 deg start: settling time [s]', m1.settle, 5);
report('Pulse: recovery time [s]', m2.recovery, 3.9);
fprintf('      5 deg start: peak %.2f / %.2f deg, torque peak %.2f, RMS %.3f N*m\n', ...
    m1.peak1, m1.peak2, m1.tauPeak, m1.tauRms);
fprintf('      Pulse:       peak %.2f / %.2f deg, torque peak %.2f, RMS %.3f N*m\n', ...
    m2.peak1, m2.peak2, m2.tauPeak, m2.tauRms);

plot_run(r1, 'LQR from 5 deg on link 1', fullfile(outdir, 'lqr_balance.png'));
plot_run(r2, 'LQR with a 0.05 N m pulse on joint 2, 1.0 to 1.1 s', fullfile(outdir, 'lqr_pulse.png'));

function report(name, value, limit)
    if value < limit, r = 'PASS'; else, r = 'FAIL'; end
    fprintf('%s  %s = %.3g (limit %.3g)\n', r, name, value, limit);
end

function plot_run(r, name, file)
    fig = figure('Color', 'w');
    subplot(2,1,1); plot(r.t, r.x(1:2,:)*180/pi, 'LineWidth', 1.5); grid on;
    ylabel('Angle [deg]'); legend('q1', 'q2'); title(name);
    subplot(2,1,2); plot(r.t(1:end-1), r.tau, 'LineWidth', 1.2); grid on;
    ylabel('Torque [N m]'); xlabel('Time [s]');
    print(fig, file, '-dpng', '-r150');
end
