%CHECK_DELAY  Section 8.3: how late can the motor torque arrive before each controller fails?
% Run from the matlab folder. Saves delay.mat, delay.csv, delay_limits.csv and delay.png in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% The controllers are not told about the delay. Its sizes, the start ranges, the number of
% starts, the run lengths and the 2 and 20 deg limits are test choices. The starts use the same
% formula and ranges as check_added_mass. Sensors and motor are ideal here.

levels = [0 1 2 5 10 20 25];                                % torque delay [ms], also whole control steps
nBal   = 50;   rangeBal   = [30*pi/180; 30*pi/180; 1; 1];   % around upright [rad, rad, rad/s, rad/s]
nSwing = 20;   rangeSwing = [0.3; 0.3; 1; 1];               % around hanging
p = params();  c = controller_params(p);
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
fprintf('Mass data: %s\n', p.massSource);

% --- The model itself ---
r0 = run_case('lqr', p.x0_balance, 2, 0, p, p, c, false);
r1 = run_case_real('lqr', p.x0_balance, 2, 0, p, p, c, false, struct('delaySteps', 0));
r2 = run_case_real('lqr', p.x0_balance, 2, 0, p, p, c, false, struct('delaySteps', 5));
okText = {'FAIL', 'PASS'};
fprintf('%s  No delay gives exactly the same run as run_case\n', okText{1 + isequal(r0.x, r1.x)});
fprintf('%s  5 ms delay applies the requested torque exactly 5 steps later\n', ...
    okText{1 + (isequal(r2.tau(6:end), r2.tau_cmd(1:end-5)) && all(r2.tau(1:5) == 0))});

% --- Longest delay from the 5 deg start, in 1 ms steps ---
fprintf('\n5 deg start, 5 s, longest delay with every shorter delay also working:\n');
fid = fopen(fullfile(outdir, 'delay_limits.csv'), 'w');
fprintf(fid, 'controller,within_2deg_ms,still_up_ms\n');
for i = 1:4
    okD = false(1, 41);  upD = false(1, 41);
    for d = 0:40
        [a, b] = count_real_starts(kinds{i}, p.x0_balance, 5, p, p, c, false, struct('delaySteps', round(d*1e-3/p.Ts)));
        okD(d+1) = a == 1;  upD(d+1) = b == 1;
        if ~upD(d+1), break; end
    end
    lim = [find([~okD true], 1), find([~upD true], 1)] - 2;               % last delay before the first failure
    fprintf('%-6s settles within 2 deg up to %d ms, stays up up to %d ms\n', names{i}, lim);
    fprintf(fid, '%s,%d,%d\n', names{i}, lim);
end
fclose(fid);

g = 1.1673039782614187;                                     % solves g^5 = g + 1
spread = @(n, range) repmat(range, 1, n).*(2*mod(0.5 + g.^(-(1:4).')*(1:n), 1) - 1);
X = {spread(nBal, rangeBal), spread(nSwing, rangeSwing) + repmat([pi;0;0;0], 1, nSwing)};
T = [5 10];  nL = numel(levels);
good = zeros(4, nL, 2);  up = zeros(4, nL, 2);

fid = fopen(fullfile(outdir, 'delay.csv'), 'w');
fprintf(fid, 'delay_ms,controller,balance_within_2deg,balance_still_up,balance_starts,swingup_within_2deg,swingup_still_up,swingup_starts\n');
fprintf('\n"2 deg" = settled within 2 deg. "Up" = still within 20 deg at the end. This takes about 10 to 20 minutes.\n');
fprintf('%-12s %-6s %18s %18s\n%-12s %-6s %9s %8s %9s %8s\n', 'Delay [ms]', '', 'Balance starts', 'Swing-ups', '', '', '2 deg', 'Up', '2 deg', 'Up');
for j = 1:nL
    opt = struct('delaySteps', round(levels(j)*1e-3/p.Ts));
    for i = 1:4
        for s = 1:2
            [good(i,j,s), up(i,j,s)] = count_real_starts(kinds{i}, X{s}, T(s), p, p, c, s == 2, opt);
        end
        fprintf('%6g ms    %-6s %6d/%-2d %5d/%-2d %6d/%-2d %5d/%-2d\n', levels(j), names{i}, ...
            good(i,j,1), nBal, up(i,j,1), nBal, good(i,j,2), nSwing, up(i,j,2), nSwing);
        fprintf(fid, '%g,%s,%d,%d,%d,%d,%d,%d\n', levels(j), names{i}, ...
            good(i,j,1), up(i,j,1), nBal, good(i,j,2), up(i,j,2), nSwing);
    end
end
fclose(fid);
save(fullfile(outdir, 'delay.mat'), 'levels', 'names', 'good', 'up', 'nBal', 'nSwing');

fig = figure('Color', 'w', 'Position', [100 100 1000 800]);
total = [nBal nSwing];  test = {'Balance only, starts near upright', 'Swing-up, starts near hanging'};
data = {good, up};  what = {'settled within 2 deg', 'still up (within 20 deg)'};
style = {'-o', '--s', '-.^', ':d'};
for v = 1:2
    for s = 1:2
        subplot(2, 2, 2*(v-1) + s); hold on; grid on;
        for i = 1:4
            plot(1:nL, 100*data{v}(i,:,s)/total(s), style{i}, 'LineWidth', 1.6);
        end
        set(gca, 'XTick', 1:nL, 'XTickLabel', arrayfun(@(a) sprintf('%g', a), levels, 'UniformOutput', false));
        axis([0.8 nL+0.2 0 105]); xlabel('Delay [ms] (steps not evenly spaced)'); ylabel('Starts [%]');
        title({test{s}, what{v}}); legend(names, 'Location', 'southwest');
    end
end
print(fig, fullfile(outdir, 'delay.png'), '-dpng', '-r150');
fprintf('\nSaved delay.png, delay.csv and delay.mat in results.\n');
