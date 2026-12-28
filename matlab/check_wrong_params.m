%CHECK_WRONG_PARAMS  Section 8.5: what if the masses, lengths and friction are not what we assumed?
% Run from the matlab folder. Saves wrong_params.mat, two CSV tables and wrong_params.png in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% The controllers keep the parameters in params.m. Only the true arm changes. l1, l2, m1, m2,
% r1, r2, I1, I2 and b1 change independently, spread evenly over each range by a fixed formula,
% so every controller and every computer gets the same sets. Ranges and number of sets are test
% choices. Sensors and motor are ideal here.

ranges = [5 10 20 30];                                      % largest change [%]
nSets  = 100;                                               % sets per range
nOne   = 40;   oneRange = 30;                               % one parameter at a time: values, range [%]
p = params();  c = controller_params(p);
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
labels = {'l1', 'l2', 'm1', 'm2', 'r1', 'r2', 'I1', 'I2', 'b1'};
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
okText = {'FAIL', 'PASS'};
fprintf('Mass data: %s\n', p.massSource);

same = vary_params(p, ones(1, 9));  twice = vary_params(p, [1 1 2 2 1 1 2 2 2]);
x = [0.4; -0.7; 1.2; -2.1];
fprintf('%s  Multipliers of 1 give back the same arm\n', okText{1 + isequal(same, p)});
d = max(abs(pendubot_dynamics(x, 1, twice) - pendubot_dynamics(x, 0.5, p)));   % twice as heavy, twice the torque
fprintf('%s  Twice the mass, inertia, friction and torque gives the same motion, within %.2g (limit 1e-9)\n', okText{1 + (d < 1e-9)}, d);

g = 1.0757660660868371;                                     % solves g^10 = g + 1
S = 2*mod(0.5 + g.^(-(1:9).')*(1:nSets), 1) - 1;            % nine columns of changes in -1..1, one set per column
x0 = {p.x0_balance, p.x0_hang};  T = [5 10];  nR = numel(ranges);
good = zeros(4, nR, 2);  used = zeros(1, nR);

fid = fopen(fullfile(outdir, 'wrong_params.csv'), 'w');
fprintf(fid, 'range_percent,controller,balance_worked,swingup_worked,sets\n');
fprintf('\nAll nine parameters wrong at once. This part takes about 15 to 30 minutes.\n');
fprintf('%-8s %-6s %14s %12s\n', 'Range', '', '5 deg balance', 'Swing-up');
for j = 1:nR
    arms = cell(1, nSets);
    for k = 1:nSets, arms{k} = vary_params(p, 1 + ranges(j)/100*S(:,k)); end
    arms = arms(~cellfun(@isempty, arms));  used(j) = numel(arms);   % skip impossible arms
    for i = 1:4
        for s = 1:2
            for k = 1:used(j)
                m = run_metrics(run_case(kinds{i}, x0{s}, T(s), 0, p, arms{k}, c, s == 2), 0);
                good(i,j,s) = good(i,j,s) + (m.settle <= T(s) - 0.5);        % must hold 2 deg for 0.5 s
            end
        end
        fprintf('+-%2d%%    %-6s %8d/%-3d %9d/%-3d\n', ranges(j), names{i}, good(i,j,1), used(j), good(i,j,2), used(j));
        fprintf(fid, '%g,%s,%d,%d,%d\n', ranges(j), names{i}, good(i,j,1), good(i,j,2), used(j));
    end
end
fclose(fid);

fid = fopen(fullfile(outdir, 'wrong_params_single.csv'), 'w');
fprintf(fid, 'parameter,LQR,PID,Fuzzy,NMPC,values\n');
fprintf('\nOne parameter wrong at a time, %d values from -%d%% to +%d%%. About 10 to 15 more minutes.\nSwing-ups that worked:\n%-10s', nOne, oneRange, oneRange, '');
fprintf('%8s', names{:});  fprintf('\n');
single = zeros(9, 4);  v = linspace(-1, 1, nOne)*oneRange/100;
for a = 1:9
    for i = 1:4
        for k = 1:nOne
            f = ones(1, 9);  f(a) = 1 + v(k);
            m = run_metrics(run_case(kinds{i}, p.x0_hang, 10, 0, p, vary_params(p, f), c, true), 0);
            single(a,i) = single(a,i) + (m.settle <= 9.5);
        end
    end
    fprintf('%-10s', labels{a});  fprintf('%8d', single(a,:));  fprintf('\n');
    fprintf(fid, '%s,%d,%d,%d,%d,%d\n', labels{a}, single(a,:), nOne);
end
fclose(fid);
for i = 1:4
    low = min(single(:,i));
    fprintf('%-6s worst with a wrong %s: %d of %d swing-ups worked\n', names{i}, strjoin(labels(single(:,i) == low), ', '), low, nOne);
end
save(fullfile(outdir, 'wrong_params.mat'), 'ranges', 'names', 'labels', 'good', 'used', 'single', 'nOne', 'oneRange', 'S');

fig = figure('Color', 'w', 'Position', [100 100 1300 420]);
test = {'5 deg balance, all parameters wrong', 'Swing-up, all parameters wrong'};
style = {'-o', '--s', '-.^', ':d'};
for s = 1:2
    subplot(1,3,s); hold on; grid on;
    for i = 1:4, plot(ranges, 100*good(i,:,s)./used, style{i}, 'LineWidth', 1.6); end
    axis([0 max(ranges)+2 0 105]); xlabel('Largest change in each parameter [%]'); ylabel('Arms that worked [%]');
    title(test{s}); legend(names, 'Location', 'southwest');
end
subplot(1,3,3); bar(100*single/nOne); grid on;
set(gca, 'XTick', 1:9, 'XTickLabel', labels); ylim([0 105]);
xlabel('The one wrong parameter'); ylabel('Swing-ups that worked [%]');
title(sprintf('Swing-up, one parameter within %d%%', oneRange)); legend(names, 'Location', 'southoutside', 'Orientation', 'horizontal');
print(fig, fullfile(outdir, 'wrong_params.png'), '-dpng', '-r150');
fprintf('\nSaved wrong_params.png, two CSV tables and wrong_params.mat in results.\n');
