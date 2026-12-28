%COMPARE_CONTROLLERS_REAL  Section 8.4: the comparison from 6.1 with every realistic effect on at once.
% Run compare_controllers first, because the ideal results come from its comparison.mat.
% Run from the matlab folder. Saves comparison_real.mat, two CSV tables and comparison_real.png in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% The starts, run lengths and 2 deg rule are the same as in compare_controllers. Runs are judged
% by the true angles, not the measured ones. Start number k uses random seed k, so every
% controller gets the same noise.

% --- The values, chosen before running ---
clear opt
opt.noiseStd        = 0.1*pi/180;      % ASSUMPTION: angle noise, standard deviation [rad], a level from 8.1
opt.encoderCounts   = 8000;            % example encoder datasheet: counts per turn
opt.estimator       = 'ekf';           % speeds estimated from the angles, from 8.1
opt.motorEnabled    = true;            % example motor datasheet: winding, back-EMF, 24 V limit (motor_params.m)
opt.delaySteps      = 2;               % ASSUMPTION: torque 2 ms late, a level from 8.3
opt.coulombFriction = [1; 1]*1e-3;     % shoulder: ASSUMPTION. elbow: example encoder datasheet, up to 0.98 mN*m [N*m]
rotorInertia        = 1.6e-4;          % example motor datasheet [kg*m^2], known to the controllers

p = params();
p.a = p.a + rotorInertia;              % the motor drives link 1 directly
c = controller_params(p);              % LQR, fuzzy and NMPC are recomputed, PID gains are fixed
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
old = fullfile(outdir, 'comparison.mat');
if ~exist(old, 'file'), error('Run compare_controllers first. It makes results/comparison.mat.'); end
ideal = load(old);
fprintf('Mass data: %s\n', p.massSource);
fprintf('Noise %.2g deg, %d counts per turn, EKF, motor with 24 V, %d ms delay, %.2g mN m friction per joint.\n', ...
    opt.noiseStd*180/pi, opt.encoderCounts, opt.delaySteps, 1e3*opt.coulombFriction(1));

% --- 1. Standard tests ---
tests = {'5 deg start', 'Pulse', 'Swing-up'};
x0s = {p.x0_balance, p.x0_upright, p.x0_hang};  Tj = [5 5 10];  d2s = [0 0.05 0];
clear standard
fid = fopen(fullfile(outdir, 'comparison_real_standard.csv'), 'w');
fprintf(fid, 'test,controller,time_ideal_s,time_real_s,final_error_ideal_deg,final_error_real_deg,rms_torque_ideal_Nm,rms_torque_real_Nm\n');
fprintf('\n%-12s %-6s %17s %19s %19s\n%-12s %-6s %8s %8s %9s %9s %9s %9s\n', '', '', 'Time to 2 deg [s]', ...
    'Final error [deg]', 'RMS torque [N m]', '', '', 'Ideal', 'Real', 'Ideal', 'Real', 'Ideal', 'Real');
for j = 1:3
    for i = 1:4
        rng(1);
        r = run_case_real(kinds{i}, x0s{j}, Tj(j), d2s(j), p, p, c, j == 3, opt);
        m = run_metrics(r, 1.1*(d2s(j) ~= 0));  standard(j,i) = m; %#ok<SAGROW>
        w = ideal.standard(j,i);
        row = [w.recovery m.recovery w.sse m.sse w.tauRms m.tauRms];
        fprintf('%-12s %-6s %8.2f %8.2f %9.2g %9.2g %9.3f %9.3f\n', tests{j}, names{i}, row);
        fprintf(fid, '%s,%s,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g\n', tests{j}, names{i}, row);
    end
end
fclose(fid);

% --- 2. Many starts ---
T = [5 10];  what = {'Balance only', 'Swing-up'};  time = cell(1, 2);
good = zeros(4, 2);  up = zeros(4, 2);  goodIdeal = zeros(4, 2);
fid = fopen(fullfile(outdir, 'comparison_real_starts.csv'), 'w');
fprintf(fid, 'set,controller,ideal_worked,real_worked,real_still_up,starts,ideal_median_s,real_median_s\n');
fprintf('\nMany starts, about 10 to 20 minutes. "Up" = still within 20 deg at the end.\n');
fprintf('%-12s %-6s %9s %9s %9s %14s %13s\n', '', '', 'Ideal', 'Real', 'Up', 'Ideal med [s]', 'Real med [s]');
for s = 1:2
    X = ideal.sets(s).x0;  n = size(X, 2);
    for i = 1:4
        [good(i,s), up(i,s), time{s}(i,:)] = count_real_starts(kinds{i}, X, T(s), p, p, c, s == 2, opt);
        ti = ideal.sets(s).time(i,:);  goodIdeal(i,s) = sum(~isnan(ti));
        tr = time{s}(i,:);                                  % NaN median if none worked
        med = [median([ti(~isnan(ti)), NaN(1, all(isnan(ti)))]), median([tr(~isnan(tr)), NaN(1, all(isnan(tr)))])];
        fprintf('%-12s %-6s %5d/%-3d %5d/%-3d %5d/%-3d %14.2f %13.2f\n', what{s}, names{i}, ...
            goodIdeal(i,s), n, good(i,s), n, up(i,s), n, med);
        fprintf(fid, '%s,%s,%d,%d,%d,%d,%.4g,%.4g\n', what{s}, names{i}, goodIdeal(i,s), good(i,s), up(i,s), n, med);
    end
end
fclose(fid);
save(fullfile(outdir, 'comparison_real.mat'), 'opt', 'rotorInertia', 'standard', 'tests', 'names', 'time', 'good', 'up', 'goodIdeal');

fig = figure('Color', 'w', 'Position', [100 100 1000 420]);
for s = 1:2
    n = size(ideal.sets(s).x0, 2);
    subplot(1,2,s); bar(100*[goodIdeal(:,s), good(:,s)]/n); grid on; ylim([0 115]);
    set(gca, 'XTick', 1:4, 'XTickLabel', names); ylabel('Starts that settled within 2 deg [%]');
    title(sprintf('%s, %d starts', what{s}, n)); legend({'Ideal (6.1)', 'All effects on'}, 'Location', 'northeast');
end
print(fig, fullfile(outdir, 'comparison_real.png'), '-dpng', '-r150');
fprintf('\nSaved comparison_real.png, two CSV tables and comparison_real.mat in results.\n');
