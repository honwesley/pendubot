%CHECK_ADDED_MASS  Section 6.3: a mass on the tip of link 2 that the controllers don't know about.
% Run from the matlab folder. Saves added_mass.mat, added_mass.csv and added_mass.png in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Tip masses, start ranges, number of starts, run lengths and the 2 deg band are test
% choices. The starts use the same formula and ranges as compare_controllers.

masses = [0 0.05 0.1 0.2 0.4];                              % [kg]
nBal   = 50;   rangeBal   = [30*pi/180; 30*pi/180; 1; 1];   % around upright [rad, rad, rad/s, rad/s]
nSwing = 20;   rangeSwing = [0.3; 0.3; 1; 1];               % around hanging
p = params();  c = controller_params(p);
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
nM = numel(masses);

% The plant with a tip mass matches a link 2 that includes the mass
m = 0.1;  q = p;                                            % combine link 2 and the mass by hand
q.m2 = p.m2 + m;  q.r2 = (p.m2*p.r2 + m*p.l2)/q.m2;
q.I2 = p.I2 + p.m2*(q.r2 - p.r2)^2 + m*(p.l2 - q.r2)^2;
q.a = p.I1 + p.m1*p.r1^2 + q.m2*p.l1^2;  q.d = q.I2 + q.m2*q.r2^2;  q.h = q.m2*p.l1*q.r2;
q.p = (p.m1*p.r1 + q.m2*p.l1)*p.g;       q.s = q.m2*q.r2*p.g;
x = [0.4; -0.7; 1.2; -2.1];
d = max(abs(pendubot_dynamics(x, 0.5, add_tip_mass(p, m)) - pendubot_dynamics(x, 0.5, q)));
if d < 1e-9, r = 'PASS'; else, r = 'FAIL'; end
fprintf('Mass data: %s\n%s  Tip-mass plant vs combined link = %.3g (limit 1e-09)\n', p.massSource, r, d);
fprintf('Link 2 without the tip mass is %.3f kg. This takes about 5 to 10 minutes.\n\n', p.m2);

g = 1.1673039782614187;                                     % solves g^5 = g + 1
spread = @(n, range) repmat(range, 1, n).*(2*mod(0.5 + g.^(-(1:4).')*(1:n), 1) - 1);
X = cell(1, 2);
X{1} = spread(nBal, rangeBal);
X{2} = spread(nSwing, rangeSwing) + repmat([pi;0;0;0], 1, nSwing);
T = [5 10];
time = {NaN(4, nM, nBal), NaN(4, nM, nSwing)};              % time to stay within 2 deg
pulse = NaN(4, nM);  peak = NaN(4, nM);  count = zeros(4, nM, 2);

fid = fopen(fullfile(outdir, 'added_mass.csv'), 'w');
fprintf(fid, 'tip_mass_kg,controller,balanced,balance_starts,swingups,swingup_starts,pulse_recovery_s,pulse_peak_q2_deg\n');
fprintf('%-9s %-6s %10s %10s %14s %14s\n', 'Tip mass', '', 'Balanced', 'Swing-ups', 'Pulse rec. [s]', 'Pulse pk q2');
for j = 1:nM
    pt = add_tip_mass(p, masses(j));
    for i = 1:4
        for s = 1:2
            for k = 1:size(X{s}, 2)
                r = run_case(kinds{i}, X{s}(:,k), T(s), 0, p, pt, c, s == 2);
                m = run_metrics(r, 0);
                if m.settle <= T(s) - 0.5, time{s}(i,j,k) = m.settle; end   % must hold 0.5 s
            end
            count(i,j,s) = sum(~isnan(time{s}(i,j,:)));
        end
        r = run_case(kinds{i}, p.x0_upright, 5, 0.05, p, pt, c, false);
        m = run_metrics(r, 1.1);  pulse(i,j) = m.recovery;  peak(i,j) = m.peak2;
        fprintf('%5.3f kg  %-6s %6d/%-3d %6d/%-3d %14.2f %10.2f deg\n', masses(j), names{i}, ...
            count(i,j,1), nBal, count(i,j,2), nSwing, pulse(i,j), peak(i,j));
        fprintf(fid, '%g,%s,%d,%d,%d,%d,%.4g,%.4g\n', masses(j), names{i}, ...
            count(i,j,1), nBal, count(i,j,2), nSwing, pulse(i,j), peak(i,j));
    end
end
fclose(fid);
save(fullfile(outdir, 'added_mass.mat'), 'masses', 'names', 'time', 'count', 'pulse', 'peak');

fig = figure('Color', 'w', 'Position', [100 100 1000 420]);
total = [nBal nSwing];  label = {'Balance only, starts near upright', 'Swing-up, starts near hanging'};
for s = 1:2
    subplot(1,2,s);
    plot(masses, 100*count(:,:,s).'/total(s), '-o', 'LineWidth', 1.6); grid on;
    axis([0 max(masses) 0 105]); xlabel('Unknown mass on link 2 tip [kg]'); ylabel('Starts that worked [%]');
    title(label{s}); legend(names, 'Location', 'southwest');
end
print(fig, fullfile(outdir, 'added_mass.png'), '-dpng', '-r150');
fprintf('\nSaved added_mass.png, added_mass.csv and added_mass.mat in results.\n');
