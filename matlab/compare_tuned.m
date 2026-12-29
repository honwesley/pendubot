%COMPARE_TUNED  Section 18.1: default and tuned gains on the same tests.
% Run from the matlab folder, about 25 minutes. Saves tuned_standard.csv, tuned_starts.csv, tuned.mat and
% tuned.png in ../results. No older result file is changed.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Default means the gains in controller_params. Tuned means controller_params_tuned, which were searched
% for on other starts near hanging and near upright, never on fast starts. The default balance gains were
% never tuned for these tests.
% The 150 test starts, run lengths and 2 deg rule are copied from compare_controllers, the realistic settings
% from compare_controllers_real. The fast starts are new: any angles, up to 10 rad/s for link 1 and
% 20 rad/s for link 2. Both sets of gains are tested on the arm in params.m.

clear out standard sets
p  = params();
pr = p;  pr.a = pr.a + 1.6e-4;                              % rotor inertia, known to the controllers
real = struct('noiseStd', 0.1*pi/180, 'encoderCounts', 8000, 'estimator', 'ekf', 'motorEnabled', true, ...
    'delaySteps', 2, 'coulombFriction', [1; 1]*1e-3);
kinds = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};  ver = {'default', 'tuned'};
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
fprintf('Mass data: %s\nElbow friction %.4g N m s/rad.\n', p.massSource, p.b2);
gains = cell(4, 2);  gainsReal = cell(4, 2);
for i = 1:4
    gains{i,1} = controller_params(p);                 gainsReal{i,1} = controller_params(pr);
    gains{i,2} = controller_params_tuned(p, kinds{i}); gainsReal{i,2} = controller_params_tuned(pr, kinds{i});
end

% --- 1. Standard tests ---
tests = {'5 deg start', 'Pulse', 'Swing-up'};
x0s = {p.x0_balance, p.x0_upright, p.x0_hang};  T = [5 5 10];  d2s = [0 0.05 0];
fid = fopen(fullfile(outdir, 'tuned_standard.csv'), 'w');
fprintf(fid, 'test,controller,gains,time_to_2deg_s,steady_error_deg,peak_torque_Nm,rms_torque_Nm,torque_travel_Nm,link2_turns\n');
for j = 1:3
    fprintf('\n%s\n%-6s %-9s %9s %12s %9s %14s %12s\n', tests{j}, '', '', 'Time [s]', 'Final error', 'RMS tau', 'Torque travel', 'Link 2 turns');
    for i = 1:4
        for v = 1:2
            r = run_case_real(kinds{i}, x0s{j}, T(j), d2s(j), p, p, gains{i,v}, j == 3, struct());
            m = run_metrics(r, 1.1*(d2s(j) ~= 0));
            m.travel = sum(abs(diff(r.tau)));                       % smaller means smoother torque
            m.turns  = sum(abs(r.x(4,:)))*p.Ts/(2*pi);              % how far link 2 travels in total
            fprintf('%-6s %-9s %9.2f %12.2g %9.3f %14.1f %12.2f\n', names{i}, ver{v}, m.recovery, m.sse, m.tauRms, m.travel, m.turns);
            fprintf(fid, '%s,%s,%s,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g\n', tests{j}, names{i}, ver{v}, ...
                m.recovery, m.sse, m.tauPeak, m.tauRms, m.travel, m.turns);
            standard(j,i,v) = m; %#ok<SAGROW>
        end
    end
end
fclose(fid);

% --- 2. Many runs: the 150 starts, ideal and realistic, then delay, wrong parameters and fast starts ---
g = 1.1673039782614187;                                     % solves g^5 = g + 1
spread = @(n, range) repmat(range, 1, n).*(2*mod(0.5 + g.^(-(1:4).')*(1:n), 1) - 1);
Xb = spread(100, [30*pi/180; 30*pi/180; 1; 1]);
Xs = spread(50, [0.3; 0.3; 1; 1]) + repmat([pi;0;0;0], 1, 50);
Xf = spread(100, [pi; pi; 10; 20]);                          % fast starts
g9 = 1.0757660660868371;                                    % solves g^10 = g + 1, as in check_wrong_params
S = 2*mod(0.5 + g9.^(-(1:9).')*(1:50), 1) - 1;
arms = cell(1, 50);
for k = 1:50, arms{k} = vary_params(p, 1 + 0.3*S(:,k)); end
arms = arms(~cellfun(@isempty, arms));  nA = numel(arms);
% name, starts, run time, swing-up allowed, options, true arms ({} means as believed)
cases = {
    'Balance ideal',                     Xb,                         5, false, struct(),               {}
    'Swing-up ideal',                    Xs,                        10, true,  struct(),               {}
    'Balance all effects on',            Xb,                         5, false, real,                   {}
    'Swing-up all effects on',           Xs,                        10, true,  real,                   {}
    'Balance 20 ms delay',               Xb(:,1:50),                 5, false, struct('delaySteps',20), {}
    'Swing-up 20 ms delay',              Xs(:,1:20),                10, true,  struct('delaySteps',20), {}
    'Swing-up arm up to 30% different',  repmat(p.x0_hang, 1, nA),  10, true,  struct(),               arms
    'Swing-up fast random starts',       Xf,                        15, true,  struct(),               {}};
nC = size(cases, 1);  out = cell(nC, 4, 2);
fid = fopen(fullfile(outdir, 'tuned_starts.csv'), 'w');
fprintf(fid, 'case,controller,gains,worked,still_up,runs,median_s,slowest_s,mean_mode_switches,median_torque_travel_Nm,median_link2_turns,most_link2_turns\n');
fprintf('\n"2 deg" = settled within 2 deg. "Up" = still within 20 deg at the end.\n');
for a = 1:nC
    [name, X, Ta, sw, opt, pts] = cases{a,:};  n = size(X, 2);  t0 = tic;
    fprintf('\n%s, %d runs\n%-6s %-9s %6s %5s %11s %12s %9s %14s %18s\n', name, n, '', '', '2 deg', 'Up', ...
        'Median [s]', 'Slowest [s]', 'Switches', 'Torque travel', 'Link 2 turns, most');
    isReal = isfield(opt, 'motorEnabled');
    for i = 1:4
        for v = 1:2
            q = struct('time', NaN(1,n), 'up', false(1,n), 'switches', zeros(1,n), 'travel', NaN(1,n), 'turns', NaN(1,n));
            for k = 1:n
                if isReal, rng(k); pb = pr; c = gainsReal{i,v}; else, pb = p; c = gains{i,v}; end
                if isempty(pts), pt = pb; else, pt = pts{k}; end
                r = run_case_real(kinds{i}, X(:,k), Ta, 0, pb, pt, c, sw, opt);
                m = run_metrics(r, 0);
                if m.settle <= Ta - 0.5, q.time(k) = m.settle; end        % must hold 0.5 s
                e = r.x(1:2, r.t >= Ta - 0.5 - p.Ts/2);
                q.up(k) = all(all(abs(atan2(sin(e), cos(e))) <= 20*pi/180));
                q.switches(k) = sum(diff([1 - sw, r.mode]) ~= 0);
                q.travel(k) = sum(abs(diff(r.tau)));
                q.turns(k)  = sum(abs(r.x(4,:)))*p.Ts/(2*pi);
            end
            ok = ~isnan(q.time);  t = [q.time(ok), NaN(1, ~any(ok))];
            w = [q.travel(q.up), NaN(1, ~any(q.up))];  u = [q.turns(q.up), NaN(1, ~any(q.up))];
            row = [sum(ok), sum(q.up), n, median(t), max(t), mean(q.switches), median(w), median(u), max(u)];
            fprintf('%-6s %-9s %6d %5d %11.2f %12.2f %9.1f %14.1f %10.2f %7.2f\n', names{i}, ver{v}, row([1 2 4:9]));
            fprintf(fid, '%s,%s,%s,%d,%d,%d,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g\n', name, names{i}, ver{v}, row);
            out{a,i,v} = q;
        end
    end
    fprintf('(%.1f min)\n', toc(t0)/60);
end
fclose(fid);
caseNames = cases(:,1);
save(fullfile(outdir, 'tuned.mat'), 'standard', 'out', 'caseNames', 'tests', 'names', 'ver', 'p', 'gains');

% --- 3. Figure: share of the 150 starts balanced by time t ---
fig = figure('Color', 'w', 'Position', [100 100 1000 420]);  col = lines(4);
for a = 1:2
    subplot(1,2,a); hold on; grid on;  n = size(cases{a,2}, 2);  Ta = cases{a,3};  h = zeros(1, 4);
    for i = 1:4
        for v = 1:2
            t = sort(out{a,i,v}.time(~isnan(out{a,i,v}.time)));
            q = stairs([0 t Ta], 100*[0 1:numel(t) numel(t)]/n, 'Color', col(i,:), 'LineWidth', 1.6);
            if v == 1, set(q, 'LineStyle', ':'); else, h(i) = q; end
        end
    end
    axis([0 Ta 0 105]); xlabel('Time to stay within 2 deg [s]'); ylabel('Starts balanced [%]');
    title(sprintf('%s (dotted = default gains)', cases{a,1})); legend(h, names, 'Location', 'southeast');
end
print(fig, fullfile(outdir, 'tuned.png'), '-dpng', '-r150');
fprintf('\nSaved tuned_standard.csv, tuned_starts.csv, tuned.mat and tuned.png in results.\n');
