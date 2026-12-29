%MAKE_VIDEOS  Section 7.1: all the final videos. Run from the matlab folder.
% Saves six MP4 files in ../results. Do not cover or resize the figure windows while it runs.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Run lengths, the push size and the 30 deg lean are test choices.

p = params();  c = controller_params(p);
kinds = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
fprintf('Mass data: %s\nThis takes several minutes.\n\n', p.massSource);

% --- 1. One video per controller: swing-up, balance, then a push on link 2 ---
% Two runs joined end to end. The second starts from the exact state where the first ended,
% with the controller memory reset. The push is 0.05 N*m for 0.1 s.
T1 = 7;  T2 = 3.5;
push = {T1 + 1, T1 + 1.6, 'Push on link 2'};
runs = cell(1, 4);
for i = 1:4
    a = run_case(kinds{i}, p.x0_hang, T1, 0, p, p, c, true);
    b = run_case(kinds{i}, a.x(:,end), T2, 0.05, p, p, c, true);
    r = struct('t', [a.t, T1 + b.t(2:end)], 'x', [a.x, b.x(:,2:end)], 'tau', [a.tau, b.tau], 'tFall', NaN);
    m1 = run_metrics(a, 0);  m2 = run_metrics(b, 1.1);
    if isnan(m1.settle) || isnan(m2.settle), s = 'FAIL'; else, s = 'PASS'; end
    fprintf('%s  %-5s upright from %.2f s, back within 2 deg %.2f s after the push\n', ...
        s, names{i}, m1.settle, m2.recovery);
    animate_pendubot(r.t, r.x, r.tau, p, ['final_' kinds{i}], push);
    close(gcf);
    runs{i} = r;
end

% --- 2. All four side by side, the same runs ---
animate_compare(runs, names, p, 'final_compare', 1, push);
close(gcf);

% --- 3. All four from a 30 deg lean, balance only, half speed ---
for i = 1:4
    runs{i} = run_case(kinds{i}, [30*pi/180; 0; 0; 0], 2.5, 0, p, p, c, false);
end
animate_compare(runs, names, p, 'final_lean30', 0.5, {0, 0.3, 'Start: 30 deg lean'});
close(gcf);
