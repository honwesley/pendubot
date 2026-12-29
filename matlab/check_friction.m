%CHECK_FRICTION  Section 8.3: how much dry (Coulomb) friction can each controller take?
% Run from the matlab folder. Saves friction.mat, friction.csv, friction_joints.csv and friction.png in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% The controllers are not told about the friction. Its sizes, the start ranges, the number of
% starts, the run lengths and the 2 and 20 deg limits are test choices. The starts use the same
% formula and ranges as check_added_mass. Sensors and motor are ideal here.

levels = [0 0.5 1 2 3 5 10 20]*1e-3;                       % Coulomb friction at each joint [N*m]
nBal   = 50;   rangeBal   = [30*pi/180; 30*pi/180; 1; 1];   % around upright [rad, rad, rad/s, rad/s]
nSwing = 20;   rangeSwing = [0.3; 0.3; 1; 1];               % around hanging
p = params();  c = controller_params(p);
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
fprintf('Mass data: %s\n', p.massSource);

% --- The model itself ---
okText = {'FAIL', 'PASS'};
r0 = run_case('lqr', p.x0_balance, 2, 0, p, p, c, false);
r1 = run_case_real('lqr', p.x0_balance, 2, 0, p, p, c, false, struct('coulombFriction', [0; 0]));
fprintf('%s  No friction gives exactly the same run as run_case\n', okText{1 + isequal(r0.x, r1.x)});
q = p;  q.tauMax = 0;  q.b1 = 0;  q.b2 = 0;  Fc = [0.01; 0.01];         % motor off, only Coulomb friction left
r = run_case_real('lqr', [2.5; 0.5; 0; 0], 2, 0, q, q, c, true, struct('coulombFriction', Fc));
E = pendubot_energy(r.x, p);
heat = trapz(r.t, sum(repmat(Fc, 1, numel(r.t)).*r.x(3:4,:).*tanh(r.x(3:4,:)/0.01), 1));
err = abs((E(1) - E(end)) - heat);
fprintf('%s  Energy lost by the free arm equals the friction heat, %.4f J, within %.1g J (limit 1e-4)\n', ...
    okText{1 + (err < 1e-4 && heat > 0)}, heat, err);

% --- Which joint matters: 5 deg start, friction at one joint only ---
one = [0 1 3 10 20]*1e-3;
fprintf('\n5 deg start, average angle error in the last second [deg]:\n%-20s', '');  fprintf('%8s', names{:});  fprintf('\n');
fid = fopen(fullfile(outdir, 'friction_joints.csv'), 'w');
fprintf(fid, 'joint,friction_mNm,LQR,PID,Fuzzy,NMPC\n');
where = {'shoulder', 'elbow'};
for s = 1:2
    for F = one
        Fc = [0; 0];  Fc(s) = F;  e = zeros(1, 4);
        for i = 1:4
            r = run_case_real(kinds{i}, p.x0_balance, 5, 0, p, p, c, false, struct('coulombFriction', Fc));
            m = run_metrics(r, 0);  e(i) = m.sse;
        end
        fprintf('%-9s %4g mN m  ', where{s}, 1e3*F);  fprintf('%8.2f', e);  fprintf('\n');
        fprintf(fid, '%s,%g,%.4g,%.4g,%.4g,%.4g\n', where{s}, 1e3*F, e);
    end
end
fclose(fid);

g = 1.1673039782614187;                                     % solves g^5 = g + 1
spread = @(n, range) repmat(range, 1, n).*(2*mod(0.5 + g.^(-(1:4).')*(1:n), 1) - 1);
X = {spread(nBal, rangeBal), spread(nSwing, rangeSwing) + repmat([pi;0;0;0], 1, nSwing)};
T = [5 10];  nL = numel(levels);
good = zeros(4, nL, 2);  up = zeros(4, nL, 2);

fid = fopen(fullfile(outdir, 'friction.csv'), 'w');
fprintf(fid, 'friction_mNm,controller,balance_within_2deg,balance_still_up,balance_starts,swingup_within_2deg,swingup_still_up,swingup_starts\n');
fprintf('\n"2 deg" = settled within 2 deg. "Up" = still within 20 deg at the end. This takes about 10 to 20 minutes.\n');
fprintf('%-12s %-6s %18s %18s\n%-12s %-6s %9s %8s %9s %8s\n', 'Friction [mN m]', '', 'Balance starts', 'Swing-ups', '', '', '2 deg', 'Up', '2 deg', 'Up');
for j = 1:nL
    opt = struct('coulombFriction', levels(j)*[1; 1]);
    for i = 1:4
        for s = 1:2
            [good(i,j,s), up(i,j,s)] = count_real_starts(kinds{i}, X{s}, T(s), p, p, c, s == 2, opt);
        end
        fprintf('%6g mN m  %-6s %6d/%-2d %5d/%-2d %6d/%-2d %5d/%-2d\n', 1e3*levels(j), names{i}, ...
            good(i,j,1), nBal, up(i,j,1), nBal, good(i,j,2), nSwing, up(i,j,2), nSwing);
        fprintf(fid, '%g,%s,%d,%d,%d,%d,%d,%d\n', 1e3*levels(j), names{i}, ...
            good(i,j,1), up(i,j,1), nBal, good(i,j,2), up(i,j,2), nSwing);
    end
end
fclose(fid);
save(fullfile(outdir, 'friction.mat'), 'levels', 'names', 'good', 'up', 'nBal', 'nSwing');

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
        set(gca, 'XTick', 1:nL, 'XTickLabel', arrayfun(@(a) sprintf('%g', a), 1e3*levels, 'UniformOutput', false));
        axis([0.8 nL+0.2 0 105]); xlabel('Friction [mN m] (steps not evenly spaced)'); ylabel('Starts [%]');
        title({test{s}, what{v}}); legend(names, 'Location', 'southwest');
    end
end
print(fig, fullfile(outdir, 'friction.png'), '-dpng', '-r150');
fprintf('\nSaved friction.png, friction.csv and friction.mat in results.\n');
