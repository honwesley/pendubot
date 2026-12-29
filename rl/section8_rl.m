function section8_rl(quick)
%SECTION8_RL  The section 8 tests for the learned controller only.
%   section8_rl         all tests, 3 networks
%   section8_rl(true)   a few runs of each test, to check that the code works. Saves nothing.
% Run from the rl folder. Saves rl_section8.csv, rl_section8.mat, rl_section8_log.txt,
% rl_section8.png and rl_recovery_map.png in ../results. Nothing from section 8 is changed.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% The networks are used as trained, on an ideal arm. They never saw noise, delay, dry friction, a
% motor model or a different arm. Settings, starts and random seeds are copied from check_noise_seeds,
% check_encoder_limit, check_motor_seeds, check_delay, check_friction, compare_controllers_real,
% check_wrong_params and recovery_map, so the results line up with the other four controllers.

if nargin < 1, quick = false; end
here = fileparts(mfilename('fullpath'));  addpath(fullfile(here, '..', 'matlab'));
outdir = fullfile(here, '..', 'results');
nets = 1:3;  if quick, nets = 1; end
few = @(n) max(1, round(n*(1 - 0.98*quick)));                 % number of runs per case
fid = 1;
if ~quick
    logfile = fullfile(outdir, 'rl_section8_log.txt');
    if exist(logfile, 'file'), delete(logfile); end
    diary(logfile);  stop = onCleanup(@() diary('off')); %#ok<NASGU>
    fid = fopen(fullfile(outdir, 'rl_section8.csv'), 'w');  shut = onCleanup(@() fclose(fid)); %#ok<NASGU>
end
if ~quick, fprintf(fid, 'test,setting,runs,seed,worked,still_up,total,median_s,slowest_s\n'); end
t0 = tic;
p = params();  deg = pi/180;
fprintf('Mass data: %s\nWorked = both angles within 2 deg for at least the last 0.5 s. Up = within 20 deg.\n', p.massSource);

% --- The copied simulation gives exactly the same run as the original ---
c = controller_params(p);  c.kind = 'lqr';
allOn = struct('noiseStd', 0.1*deg, 'encoderCounts', 8000, 'estimator', 'ekf', 'motorEnabled', true, ...
    'delaySteps', 2, 'coulombFriction', [1; 1]*1e-3);
cl = c;  cl.controller = @hybrid_controller;
rng(1);  a = run_case_real('lqr', p.x0_balance, 1, 0, p, p, c, false, allOn);
rng(1);  b = run_case_real_rl(p.x0_balance, 1, 0, p, p, cl, false, allOn);
okText = {'FAIL', 'PASS'};
fprintf('%s  LQR gives the same run in run_case_real and run_case_real_rl\n', okText{1 + isequal(a.x, b.x)});
assert(isequal(a.x, b.x), 'The copied simulation differs from run_case_real.m.');

for i = nets
    C(i) = struct('net', load_network(sprintf('swingup_seed%d', i)), 'controller', @rl_controller, ...
        'nMem', 2, 'Vlose', Inf); %#ok<AGROW>
end
g = 1.1673039782614187;                                       % same start formula as section 6.1
spread = @(n, range) repmat(range, 1, n).*(2*mod(0.5 + g.^(-(1:4).')*(1:n), 1) - 1);
near = @(n) spread(n, [30*deg; 30*deg; 1; 1]);
hang = @(n) spread(n, [0.3; 0.3; 1; 1]) + repmat([pi;0;0;0], 1, n);
same = @(x, n) repmat(x, 1, n);
R = struct('test', {}, 'setting', {}, 'runs', {}, 'seed', {}, 'worked', {}, 'up', {}, 'total', {}, 'time', {}, 'm', {});

% --- 8.1 Noise, 10 patterns ---
est = {'filtered', 'ekf'};
for e = 1:2
    for s = [0.05 0.1 0.2 0.5 1]
        opt = struct('estimator', est{e}, 'noiseStd', s*deg);  what = sprintf('%s %g deg', est{e}, s);
        go('noise', what, '5 deg start', same(p.x0_balance, few(10)), 5, 0, p, opt);
        go('noise', what, 'pulse', same(p.x0_upright, few(10)), 5, 0.05, p, opt);
        go('noise', what, 'swing-up', same(p.x0_hang, few(10)), 10, 0, p, opt);
    end
end
% --- 8.2 Encoder, 10 starts ---
for e = 1:2
    for s = [2.^(6:10) 8000]
        opt = struct('estimator', est{e}, 'encoderCounts', s);  what = sprintf('%s %d counts', est{e}, s);
        go('encoder', what, 'balance', spread(few(10), [5*deg; 5*deg; 0.2; 0.2]), 5, 0, p, opt);
        go('encoder', what, 'swing-up', hang(few(10)), 10, 0, p, opt);
    end
end
% --- 8.2 Motor with rotor inertia, 20 patterns ---
pm = p;  pm.a = p.a + 1.60e-4;                                % known to the Kalman filter, not to the network
for ke = [0.210 0.320]
    opt = struct('estimator', 'ekf', 'noiseStd', 0.1*deg, 'encoderCounts', 8000, 'motorEnabled', true, 'motorKe', ke);
    what = sprintf('ke %.3f', ke);
    go('motor', what, '5 deg start', same(p.x0_balance, few(20)), 5, 0, pm, opt, pm);
    go('motor', what, 'swing-up', same(p.x0_hang, few(20)), 10, 0, pm, opt, pm);
end
% --- 8.3 Delay ---
for s = [0 1 2 5 10 20 25]
    opt = struct('delaySteps', round(s*1e-3/p.Ts));  what = sprintf('%d ms', s);
    go('delay', what, 'balance', near(few(50)), 5, 0, p, opt);
    go('delay', what, 'swing-up', hang(few(20)), 10, 0, p, opt);
end
for i = nets                                                  % longest delay from 5 deg, in 1 ms steps
    fine = true;  lim = [-1 -1];
    for s = 0:40*(1 - quick)
        [w, u] = many(C(i), p.x0_balance, 5, 0, p, p, struct('delaySteps', round(s*1e-3/p.Ts)));
        fine = fine && w;  if fine, lim(1) = s; end
        if u, lim(2) = s; else, break; end
    end
    fprintf('Seed %d, 5 deg start: settles within 2 deg up to %d ms, stays up up to %d ms\n', i, lim);
    limits(i,:) = lim; %#ok<AGROW>
end
% --- 8.3 Dry friction ---
for s = [0 0.5 1 2 3 5 10 20]
    opt = struct('coulombFriction', s*1e-3*[1; 1]);  what = sprintf('%g mNm', s);
    go('friction', what, 'balance', near(few(50)), 5, 0, p, opt);
    go('friction', what, 'swing-up', hang(few(20)), 10, 0, p, opt);
end
% --- 8.4 Everything at once ---
go('all at once', 'section 8.4', '5 deg start', p.x0_balance, 5, 0, pm, allOn, pm);
go('all at once', 'section 8.4', 'pulse', p.x0_upright, 5, 0.05, pm, allOn, pm);
go('all at once', 'section 8.4', 'swing-up', p.x0_hang, 10, 0, pm, allOn, pm);
go('all at once', 'section 8.4', '100 starts near upright', near(few(100)), 5, 0, pm, allOn, pm);
go('all at once', 'section 8.4', '50 starts near hanging', hang(few(50)), 10, 0, pm, allOn, pm);
% --- 8.5 Wrong parameters, 100 arms ---
g9 = 1.0757660660868371;  S = 2*mod(0.5 + g9.^(-(1:9).')*(1:100), 1) - 1;
for s = [5 10 20 30]
    arms = {};
    for k = 1:few(100), arms{k} = vary_params(p, 1 + s/100*S(:,k)); end
    arms = arms(~cellfun(@isempty, arms));  what = sprintf('+-%d%%', s);
    go('wrong parameters', what, '5 deg start', same(p.x0_balance, numel(arms)), 5, 0, arms, struct());
    go('wrong parameters', what, 'swing-up', same(p.x0_hang, numel(arms)), 10, 0, arms, struct());
end
labels = {'l1', 'l2', 'm1', 'm2', 'r1', 'r2', 'I1', 'I2', 'friction'};  v = linspace(-0.3, 0.3, 40);
for a = 1:9
    arms = {};
    for k = 1:few(40), f = ones(1, 9);  f(a) = 1 + v(k);  arms{k} = vary_params(p, f); end
    go('one wrong parameter', labels{a}, 'swing-up', same(p.x0_hang, numel(arms)), 10, 0, arms, struct());
end
% --- 8.6 Recovery map ---
[A1, A2] = meshgrid(linspace(-40, 40, 21), linspace(-60, 60, 21));
grid4 = [A1(:).'; A2(:).'; zeros(2, 441)]*deg;
go('recovery map', '441 starts', 'balance', grid4(:, 1:few(441)), 5, 0, p, struct());

fprintf('\nFinished in %.1f min.\n', toc(t0)/60);
if quick, fprintf('Quick check only, nothing saved.\n'); return; end
save(fullfile(outdir, 'rl_section8.mat'), 'R', 'limits');
plot_section8_rl();
fprintf('Saved rl_section8.csv, rl_section8.mat, rl_section8_log.txt and 2 figures in results.\n');

    function go(test, setting, runs, X, T, push, trueArm, o, known)
        % One case for every network. trueArm: one arm, or one per run. known: arm the Kalman filter knows.
        if nargin < 9, known = p; end
        for j = nets
            [isOk, isUp, tm, mm] = many(C(j), X, T, push, known, trueArm, o);
            t = tm(isOk);  if isempty(t), t = NaN; end
            R(end+1) = struct('test', test, 'setting', setting, 'runs', runs, 'seed', j, 'worked', sum(isOk), ...
                'up', sum(isUp), 'total', numel(isOk), 'time', tm, 'm', mm);
            fprintf('%-20s %-20s %-24s seed %d  worked %3d/%-3d  up %3d/%-3d  median %5.2f s\n', ...
                test, setting, runs, j, sum(isOk), numel(isOk), sum(isUp), numel(isOk), median(t));
            if fid > 1
                fprintf(fid, '%s,%s,%s,%d,%d,%d,%d,%.4g,%.4g\n', test, setting, runs, j, sum(isOk), sum(isUp), numel(isOk), median(t), max(t));
            end
        end
    end
end

function [worked, up, time, M] = many(c, X, T, d2, pk, pt, opt)
% Same rules as count_real_starts.m. Run k uses random seed k.
n = size(X, 2);  time = NaN(1, n);  up = false(1, n);  swing = T > 5;
M = struct('sse', [], 'rms', [], 'volts', []);
for k = 1:n
    rng(k);
    arm = pt;  if iscell(pt), arm = pt{k}; end
    r = run_case_real_rl(X(:,k), T, d2, pk, arm, c, swing, opt);
    m = run_metrics(r, 1.1*(d2 ~= 0));
    if m.settle <= T - 0.5, time(k) = m.recovery; end
    q = r.x(1:2, r.t >= T - 0.5 - pk.Ts/2);
    up(k) = all(all(abs(atan2(sin(q), cos(q))) <= 20*pi/180));
    M.sse(k) = m.sse;  M.rms(k) = m.tauRms;  M.volts(k) = max(abs(r.voltage));
end
worked = ~isnan(time);
end
