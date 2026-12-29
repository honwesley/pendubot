function export_video_motions(outdir, n)
%EXPORT_VIDEO_MOTIONS  Section 19: save the arm motions that the launch video plays back.
%   export_video_motions                 writes to ../video/motion
%   export_video_motions('some/folder')  writes somewhere else
%   export_video_motions('some/folder', 2)  quick trial: 2 realistic starts per controller, not 50
% Run from the matlab folder. No figures. Run it again after changing the gains or the network,
% and the video uses the new motions.
%
% Each CSV has the time in seconds, then two columns per arm: q1 and q2 in radians, 60 rows a second.
% check.csv has the numbers behind the words on screen, and the last lines printed say PASS or FAIL.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

here = fileparts(mfilename('fullpath'));
if nargin < 2, n = 50; end
if nargin < 1, outdir = fullfile(here, '..', 'video', 'motion'); end
if ~exist(outdir, 'dir'), mkdir(outdir); end
addpath(fullfile(here, '..', 'rl'));
p = params();  c = controller_params(p);
kinds = {'lqr', 'pid', 'fuzzy', 'nmpc'};
fprintf('Mass data: %s\n', p.massSource);
chk = fopen(fullfile(outdir, 'check.csv'), 'w');
fprintf(chk, 'test,arm,time_to_2deg_s\n');
clear a

% --- Shots 2, 4, 7 and 11: swing-up from hanging, same run as compare_controllers ---
for i = 1:4
    a(i) = run_case(kinds{i}, p.x0_hang, 10, 0, p, p, c, true); %#ok<AGROW>
end
tSwing = report(chk, 'swing-up', kinds, a, 0);
save_motion(outdir, 'swingup.csv', kinds, a, p);

% --- Shot 8: 0.05 N*m push on link 2 from 1.0 to 1.1 s, same run as compare_controllers ---
for i = 1:4
    a(i) = run_case(kinds{i}, p.x0_upright, 5, 0.05, p, p, c, false);
end
tPush = report(chk, 'push', kinds, a, 1.1);
save_motion(outdir, 'push.csv', kinds, a, p);

% --- Shot 9: 30 deg lean (the file keeps its old name), balance only, same run as make_videos ---
for i = 1:4
    a(i) = run_case(kinds{i}, [30*pi/180; 0; 0; 0], 2.5, 0, p, p, c, false);
end
tLean = report(chk, '30 deg lean', kinds, a, 0);
save_motion(outdir, 'lean32.csv', kinds, a, p);

% --- Shot 4: motor off, elbow bent 70 deg and let go. The 70 deg is chosen for looks ---
% Balance only and already past 90 deg, so run_case keeps the motor off from the start.
r = run_case('lqr', [pi; 70*pi/180; 0; 0], 4, 0, p, p, c, false);
save_motion(outdir, 'free_elbow.csv', {'free'}, r, p);

% --- Shot 11: the learned controller, swing-up from hanging, same run as compare_rl ---
r = run_case_rl(load_network('swingup_seed1'), p.x0_hang, 10, 0, p, true);
tRl = report(chk, 'swing-up', {'learned_seed1'}, r, 0);
save_motion(outdir, 'learned.csv', {'learned'}, r, p);

% --- Shot 10: the 200 realistic swing-ups, same settings, starts and noise as compare_controllers_real ---
fprintf('%d realistic swing-ups. This is the slow part.\n', 4*n);
opt = struct('noiseStd', 0.1*pi/180, 'encoderCounts', 8000, 'estimator', 'ekf', 'motorEnabled', true, ...
    'delaySteps', 2, 'coulombFriction', [1; 1]*1e-3);
pr = p;  pr.a = pr.a + 1.6e-4;  cr = controller_params(pr);     % rotor inertia, known to the controllers
g = 1.1673039782614187;
X = repmat([0.3; 0.3; 1; 1], 1, n).*(2*mod(0.5 + g.^(-(1:4).')*(1:n), 1) - 1) + repmat([pi;0;0;0], 1, n);
ok = 0;  arms = cell(1, 4*n);  t0 = tic;
for i = 1:4
    good = 0;
    for k = 1:n
        rng(k);
        r = run_case_real(kinds{i}, X(:,k), 10, 0, pr, pr, cr, true, opt);
        m = run_metrics(r, 0);
        good = good + (m.settle <= 9.5);
        fprintf(chk, 'realistic swing-up,%s_%d,%.4g\n', kinds{i}, k, m.settle);
        j = (i-1)*n + k;  arms{j} = sprintf('%s_%d', kinds{i}, k);
        field(j) = struct('t', r.t, 'x', r.x); %#ok<AGROW>
    end
    fprintf('%-6s %d of %d worked, %.1f min so far\n', kinds{i}, good, n, toc(t0)/60);
    ok = ok + good;
end
save_motion(outdir, 'field.csv', arms, field, pr);
fclose(chk);

% --- Do the words on screen still hold? ---
say(all(~isnan([tSwing tRl])), 'Shots 7 and 11: every arm swings up');
say(all(~isnan(tPush)), 'Shot 8: "It recovers." is true for all four');
say(all(isnan(tLean(1:3))) && ~isnan(tLean(4)), 'Shot 9: "Only NMPC stands." is true');
say(ok == 200, sprintf('Shot 10: %d of 200 swing up', ok));
fprintf('Saved the motions in %s\n', outdir);
end

function t = report(chk, test, names, runs, tEnd)
t = zeros(1, numel(runs));
for i = 1:numel(runs)
    m = run_metrics(runs(i), tEnd);  t(i) = m.recovery;
    fprintf('%-12s %-14s %6.2f s\n', test, names{i}, t(i));
    fprintf(chk, '%s,%s,%.4g\n', test, names{i}, t(i));
end
end

function save_motion(outdir, file, names, runs, p)
step = round(1/60/p.Ts);                                    % 17 ms, a little under 60 rows a second
k = 1:step:numel(runs(1).t);
M = runs(1).t(k);  head = 't';
for i = 1:numel(runs)
    M = [M; runs(i).x(1:2, k)]; %#ok<AGROW>
    head = sprintf('%s,%s_q1,%s_q2', head, names{i}, names{i});
end
fid = fopen(fullfile(outdir, file), 'w');
fprintf(fid, '%s\n', head);
fprintf(fid, ['%.3f' repmat(',%.4f', 1, size(M,1)-1) '\n'], M);
fclose(fid);
end

function say(ok, text)
if ok, s = 'PASS'; else, s = 'FAIL'; end
fprintf('%s  %s\n', s, text);
end
