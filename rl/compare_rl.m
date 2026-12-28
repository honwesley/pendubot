%COMPARE_RL  Section 14.3: the trained networks on the same tests as the other four controllers.
% Run from the rl folder. Takes a few minutes. Saves rl_standard.csv, rl_starts.csv, rl_comparison.mat
% and rl_comparison.png in ../results. No toolbox needed.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% The starts, run lengths, 2 deg band and success rule are copied from compare_controllers.m.
% The networks were trained in MuJoCo, never on these starts. Every seed is reported.

clear rlStandard rlSets                                     % in case older variables use these names
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'matlab'));
outdir = fullfile(here, '..', 'results');
p = params();  seeds = 1:3;
fprintf('Mass data: %s\n', p.massSource);

% --- 1. Standard tests ---
tests = {'5 deg start', 'Pulse', 'Swing-up'};
x0s = {p.x0_balance, p.x0_upright, p.x0_hang};  T = [5 5 10];  d2s = [0 0.05 0];
fid = fopen(fullfile(outdir, 'rl_standard.csv'), 'w');
fprintf(fid, 'test,seed,time_to_2deg_s,peak_q1_deg,peak_q2_deg,overshoot_q1_deg,steady_error_deg,peak_torque_Nm,rms_torque_Nm\n');
for j = 1:3
    fprintf('\n%s, %d s\n%-6s %8s %9s %9s %11s %9s %8s\n', tests{j}, T(j), '', 'Time [s]', ...
        'Peak q1', 'Peak q2', 'Final error', 'Peak tau', 'RMS tau');
    for i = seeds
        r = run_case_rl(load_network(sprintf('swingup_seed%d', i)), x0s{j}, T(j), d2s(j), p, j == 3);
        m = run_metrics(r, 1.1*(d2s(j) ~= 0));
        if j ~= 1, m.overshoot = NaN; end
        fprintf('Seed %d %8.2f %9.2f %9.2f %11.2g %9.2f %8.3f\n', i, m.recovery, m.peak1, m.peak2, m.sse, m.tauPeak, m.tauRms);
        fprintf(fid, '%s,%d,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g\n', tests{j}, i, m.recovery, m.peak1, ...
            m.peak2, m.overshoot, m.sse, m.tauPeak, m.tauRms);
        rlStandard(j,i) = m; %#ok<SAGROW>
    end
end
fclose(fid);

% --- 2. The 150 starts ---
nSwing = 50;   rangeSwing = [0.3; 0.3; 1; 1];
nBal   = 100;  rangeBal   = [30*pi/180; 30*pi/180; 1; 1];
g = 1.1673039782614187;
spread = @(n, range) repmat(range, 1, n).*(2*mod(0.5 + g.^(-(1:4).')*(1:n), 1) - 1);
rlSets(1).name = 'Balance only starts near upright';  rlSets(1).x0 = spread(nBal, rangeBal);  rlSets(1).T = 5;
rlSets(2).name = 'Swing-up starts near hanging';      rlSets(2).T = 10;
rlSets(2).x0 = spread(nSwing, rangeSwing) + repmat([pi;0;0;0], 1, nSwing);
fid = fopen(fullfile(outdir, 'rl_starts.csv'), 'w');
fprintf(fid, 'set,seed,balanced,starts,median_s,slowest_s,median_rms_torque_Nm\n');
for s = 1:2
    n = size(rlSets(s).x0, 2);  rlSets(s).time = NaN(numel(seeds), n);  rlSets(s).rms = NaN(numel(seeds), n);
    fprintf('\n%s, %d starts, %d s each\n%-6s %9s %11s %12s %14s\n', rlSets(s).name, n, rlSets(s).T, ...
        '', 'Balanced', 'Median [s]', 'Slowest [s]', 'RMS tau [N m]');
    for i = seeds
        net = load_network(sprintf('swingup_seed%d', i));
        for k = 1:n
            r = run_case_rl(net, rlSets(s).x0(:,k), rlSets(s).T, 0, p, s == 2);
            m = run_metrics(r, 0);
            if m.settle <= rlSets(s).T - 0.5, rlSets(s).time(i,k) = m.settle; end   % must hold 0.5 s
            rlSets(s).rms(i,k) = m.tauRms;
        end
        ok = ~isnan(rlSets(s).time(i,:));  t = [rlSets(s).time(i,ok), NaN(1, ~any(ok))];
        row = [sum(ok), median(t), max(t), median([rlSets(s).rms(i,ok), NaN(1, ~any(ok))])];
        fprintf('Seed %d %4d/%-4d %11.2f %12.2f %14.3f\n', i, row(1), n, row(2:4));
        fprintf(fid, '%s,%d,%d,%d,%.4g,%.4g,%.4g\n', rlSets(s).name, i, row(1), n, row(2:4));
    end
end
fclose(fid);
save(fullfile(outdir, 'rl_comparison.mat'), 'rlStandard', 'rlSets', 'tests');

% --- 3. Figure: share of starts balanced by time t, with the other four from comparison.mat ---
fig = figure('Color', 'w', 'Position', [100 100 1000 420]);
old = load(fullfile(outdir, 'comparison.mat'), 'sets', 'names');
for s = 1:2
    subplot(1,2,s); hold on; grid on;  n = size(rlSets(s).x0, 2);
    for i = 1:4
        t = sort(old.sets(s).time(i, ~isnan(old.sets(s).time(i,:))));
        stairs([0 t rlSets(s).T], 100*[0 1:numel(t) numel(t)]/n, 'LineWidth', 1.6);
    end
    for i = seeds
        t = sort(rlSets(s).time(i, ~isnan(rlSets(s).time(i,:))));
        stairs([0 t rlSets(s).T], 100*[0 1:numel(t) numel(t)]/n, 'k', 'LineWidth', 1);
    end
    axis([0 rlSets(s).T 0 105]); xlabel('Time to stay within 2 deg [s]'); ylabel('Starts balanced [%]');
    title(rlSets(s).name); legend([old.names, {'RL, 3 seeds'}], 'Location', 'southeast');
end
print(fig, fullfile(outdir, 'rl_comparison.png'), '-dpng', '-r150');
fprintf('\nSaved rl_standard.csv, rl_starts.csv, rl_comparison.mat and rl_comparison.png in results.\n');
