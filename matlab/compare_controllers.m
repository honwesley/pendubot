%COMPARE_CONTROLLERS  Sections 6.1 and 6.2: LQR, PID, fuzzy and NMPC on the same tests.
% Run from the matlab folder. Saves comparison.mat, two CSV tables and 2 figures in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Start ranges, number of starts, run lengths and the 2 deg band are test choices.
% The starts are spread evenly over the ranges by a fixed formula, so every controller
% and every computer gets the same ones.

clear standard sets                                         % in case older variables use these names
nSwing = 50;   rangeSwing = [0.3; 0.3; 1; 1];               % around hanging [rad, rad, rad/s, rad/s]
nBal   = 100;  rangeBal   = [30*pi/180; 30*pi/180; 1; 1];   % around upright
p = params();  c = controller_params(p);
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
fprintf('Mass data: %s\nThis takes several minutes.\n', p.massSource);

% --- 1. Standard tests ---
tests = {'5 deg start', 'Pulse', 'Swing-up'};
x0s = {p.x0_balance, p.x0_upright, p.x0_hang};  T = [5 5 10];  d2s = [0 0.05 0];
fid = fopen(fullfile(outdir, 'comparison_standard.csv'), 'w');
fprintf(fid, 'test,controller,time_to_2deg_s,peak_q1_deg,peak_q2_deg,overshoot_q1_deg,steady_error_deg,peak_torque_Nm,rms_torque_Nm\n');
for j = 1:3
    fprintf('\n%s, %d s\n%-6s %8s %9s %9s %10s %11s %9s %8s\n', tests{j}, T(j), '', 'Time [s]', ...
        'Peak q1', 'Peak q2', 'Overshoot', 'Final error', 'Peak tau', 'RMS tau');
    for i = 1:4
        r = run_case(kinds{i}, x0s{j}, T(j), d2s(j), p, p, c, j == 3);
        m = run_metrics(r, 1.1*(d2s(j) ~= 0));
        if j ~= 1, m.overshoot = NaN; end                   % only defined for the 5 deg start
        row = [m.recovery m.peak1 m.peak2 m.overshoot m.sse m.tauPeak m.tauRms];
        fprintf('%-6s %8.2f %9.2f %9.2f %10.2f %11.2g %9.2f %8.3f\n', names{i}, row);
        fprintf(fid, '%s,%s,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g\n', tests{j}, names{i}, row);
        standard(j,i) = m; %#ok<SAGROW>
    end
end
fclose(fid);

% --- 2. Many starts ---
g = 1.1673039782614187;                                     % solves g^5 = g + 1
spread = @(n, range) repmat(range, 1, n).*(2*mod(0.5 + g.^(-(1:4).')*(1:n), 1) - 1);
sets(1).name = 'Balance only, starts near upright';
sets(1).x0 = spread(nBal, rangeBal);                             sets(1).T = 5;
sets(2).name = 'Swing-up, starts near hanging';
sets(2).x0 = spread(nSwing, rangeSwing) + repmat([pi;0;0;0], 1, nSwing);  sets(2).T = 10;
fid = fopen(fullfile(outdir, 'comparison_starts.csv'), 'w');
fprintf(fid, 'set,controller,balanced,starts,median_s,slowest_s,mean_mode_switches,median_rms_torque_Nm\n');
for s = 1:2
    n = size(sets(s).x0, 2);
    sets(s).time = NaN(4, n);  sets(s).rms = NaN(4, n);  sets(s).switches = zeros(4, n);
    late = 0;  solves = 0;  cpu = [];
    fprintf('\n%s, %d starts, %d s each\n', sets(s).name, n, sets(s).T);
    fprintf('%-6s %9s %11s %12s %9s %15s\n', '', 'Balanced', 'Median [s]', 'Slowest [s]', 'Switches', 'RMS tau [N m]');
    for i = 1:4
        for k = 1:n
            r = run_case(kinds{i}, sets(s).x0(:,k), sets(s).T, 0, p, p, c, s == 2);
            m = run_metrics(r, 0);
            if m.settle <= sets(s).T - 0.5, sets(s).time(i,k) = m.settle; end   % must hold 0.5 s
            sets(s).rms(i,k) = m.tauRms;
            sets(s).switches(i,k) = sum(diff([1 - (s == 2), r.mode]) ~= 0);
            if i == 4 && s == 1, cpu = [cpu, r.cpu(1:round(c.nmpc.Ts/p.Ts):end)]; end %#ok<AGROW>
        end
        ok = ~isnan(sets(s).time(i,:));  t = sort(sets(s).time(i,ok));
        if isempty(t), t = NaN; end
        row = [sum(ok), median(t), max(t), mean(sets(s).switches(i,:)), median([sets(s).rms(i,ok), NaN(1, ~any(ok))])];
        fprintf('%-6s %4d/%-4d %11.2f %12.2f %9.1f %15.3f\n', names{i}, row(1), n, row(2:5));
        fprintf(fid, '%s,%s,%d,%d,%.4g,%.4g,%.4g,%.4g\n', strrep(sets(s).name, ',', ''), names{i}, row(1), n, row(2:5));
    end
    if s == 1
        cpu = 1e3*cpu(cpu > 0);                             % zero means the motor was off
        fprintf('NMPC solve time on this computer: median %.1f ms, worst %.1f ms, over %.0f ms in %.1f%% of solves\n', ...
            median(cpu), max(cpu), 1e3*c.nmpc.Ts, 100*mean(cpu > 1e3*c.nmpc.Ts));
    end
end
fclose(fid);
save(fullfile(outdir, 'comparison.mat'), 'standard', 'sets', 'tests', 'names');

% --- 3. Figures ---
fig = figure('Color', 'w', 'Position', [100 100 1000 420]);  % share of starts balanced by time t
for s = 1:2
    subplot(1,2,s); hold on; grid on;  n = size(sets(s).x0, 2);
    for i = 1:4
        t = sort(sets(s).time(i, ~isnan(sets(s).time(i,:))));
        stairs([0 t sets(s).T], 100*[0 1:numel(t) numel(t)]/n, 'LineWidth', 1.6);
    end
    axis([0 sets(s).T 0 105]); xlabel('Time to stay within 2 deg [s]'); ylabel('Starts balanced [%]');
    title(sets(s).name); legend(names, 'Location', 'southeast');
end
print(fig, fullfile(outdir, 'comparison_starts.png'), '-dpng', '-r150');

fig = figure('Color', 'w', 'Position', [100 100 1000 800]);  % which balance starts worked
x0 = sets(1).x0*180/pi;
for i = 1:4
    subplot(2,2,i); hold on; grid on;  ok = ~isnan(sets(1).time(i,:));
    plot(x0(1,ok), x0(2,ok), 'o', 'Color', [0 0.45 0.74], 'MarkerFaceColor', [0 0.45 0.74], 'MarkerSize', 5);
    plot(x0(1,~ok), x0(2,~ok), 'x', 'Color', [0.85 0.33 0.10], 'MarkerSize', 8, 'LineWidth', 1.6);
    axis([-32 32 -32 32]); xlabel('Start q1 [deg]'); ylabel('Start q2 [deg]');
    title(sprintf('%s: %d of %d balanced (x = failed)', names{i}, sum(ok), numel(ok)));
end
print(fig, fullfile(outdir, 'comparison_region.png'), '-dpng', '-r150');
fprintf('\nSaved 2 figures, 2 tables and comparison.mat in results.\n');
