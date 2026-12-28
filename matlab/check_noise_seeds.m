%CHECK_NOISE_SEEDS  Section 8.1: angle noise, with every case repeated for several noise patterns.
% Run from the matlab folder. Saves noise_seeds.csv, noise_seeds.mat, noise_seeds.png and
% speed_estimates.png in ../results. Designed and simulated, not built.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% ASSUMPTIONS, all test choices: noise levels (standard deviation of each angle reading),
% number of noise patterns, run lengths and the 2 deg band. No motor model, no encoder steps.
% The Kalman filter is given the exact torque and the exact plant parameters.

clear time count n word t
noise  = [0.05 0.1 0.2 0.5 1];                              % [deg]
nSeeds = 10;                                                % noise patterns per case
p = params();  c = controller_params(p);
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
ests   = {'filtered', 'ekf'};              estNames = {'Simple filter', 'Kalman filter'};
tests  = {'5 deg start', 'Pulse', 'Swing-up'};
x0s = {p.x0_balance, p.x0_upright, p.x0_hang};  T = [5 5 10];  d2s = [0 0.05 0];
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
nN = numel(noise);
time = NaN(4, 2, nN, 3, nSeeds);                            % time to stay within 2 deg [s]
fprintf('Mass data: %s\nA run works if both angles stay within 2 deg for the last 0.5 s.\n', p.massSource);
fprintf('This may take 10 minutes or more.\n\n');

fid = fopen(fullfile(outdir, 'noise_seeds.csv'), 'w');
fprintf(fid, 'estimator,noise_deg,controller,test,worked,patterns,median_s,slowest_s\n');
fprintf('%-14s %-9s %-6s %12s %12s %12s\n', 'Speed from', 'Noise', '', tests{:});
for e = 1:2
    for j = 1:nN
        opt = struct('estimator', ests{e}, 'noiseStd', noise(j)*pi/180);
        for i = 1:4
            for s = 1:3
                for k = 1:nSeeds
                    rng(k);                                 % same patterns for every controller
                    r = run_case_real(kinds{i}, x0s{s}, T(s), d2s(s), p, p, c, s == 3, opt);
                    m = run_metrics(r, 1.1*(d2s(s) ~= 0));
                    if m.settle <= T(s) - 0.5, time(i,e,j,s,k) = m.recovery; end
                end
                t = squeeze(time(i,e,j,s,:));  t = t(~isnan(t));  n(s) = numel(t); %#ok<SAGROW>
                if isempty(t), t = NaN; end
                fprintf(fid, '%s,%g,%s,%s,%d,%d,%.4g,%.4g\n', ests{e}, noise(j), names{i}, tests{s}, ...
                    n(s), nSeeds, median(t), max(t));
            end
            fprintf('%-14s %4.2f deg  %-6s %9d/%-2d %9d/%-2d %9d/%-2d\n', estNames{e}, noise(j), names{i}, ...
                n(1), nSeeds, n(2), nSeeds, n(3), nSeeds);
        end
    end
end
fclose(fid);
count = sum(~isnan(time), 5);                               % controller, estimator, noise, test

fprintf('\nMost noise where every run worked, in all three tests, with all lower levels working too\n');
fprintf('%-6s %15s %15s\n', '', estNames{:});
for i = 1:4
    for e = 1:2
        good = squeeze(all(count(i,e,:,:) == nSeeds, 4));
        last = find([~good(:); true], 1) - 1;
        if last == 0, word{e} = sprintf('under %g deg', noise(1)); %#ok<SAGROW>
        else, word{e} = sprintf('%g deg', noise(last)); end %#ok<SAGROW>
    end
    fprintf('%-6s %15s %15s\n', names{i}, word{:});
end
save(fullfile(outdir, 'noise_seeds.mat'), 'noise', 'nSeeds', 'names', 'ests', 'tests', 'time', 'count');

fig = figure('Color', 'w', 'Position', [100 100 1100 650]);
for e = 1:2
    for s = 1:3
        subplot(2, 3, 3*(e-1) + s);
        semilogx(noise, 100*squeeze(count(:,e,:,s)).'/nSeeds, '-o', 'LineWidth', 1.6); grid on;
        axis([min(noise) max(noise) 0 105]); set(gca, 'XTick', noise, 'XTickLabel', cellstr(num2str(noise(:))));
        xlabel('Angle noise [deg]'); ylabel('Runs that worked [%]');
        title(sprintf('%s: %s', estNames{e}, tests{s}));
        if e == 1 && s == 1, legend(names, 'Location', 'southwest'); end
    end
end
print(fig, fullfile(outdir, 'noise_seeds.png'), '-dpng', '-r150');

fig = figure('Color', 'w', 'Position', [100 100 1100 650]);  % true against estimated speed
for e = 1:2
    rng(1);
    r = run_case_real('lqr', p.x0_hang, 4, 0, p, p, c, true, ...
        struct('estimator', ests{e}, 'noiseStd', 0.1*pi/180));
    for q = 1:2
        subplot(2, 2, 2*(q-1) + e); hold on; grid on;
        plot(r.t, r.x(q+2,:), 'Color', [0 0.45 0.74], 'LineWidth', 2.5);
        plot(r.t(1:end-1), r.xhat(q+2,:), 'Color', [0.85 0.33 0.10]);
        xlabel('Time [s]'); ylabel(sprintf('Joint %d speed [rad/s]', q));
        title(sprintf('%s, LQR swing-up, 0.1 deg noise', estNames{e}));
        legend('True', 'Estimated');
    end
end
print(fig, fullfile(outdir, 'speed_estimates.png'), '-dpng', '-r150');
fprintf('\nSaved noise_seeds.csv, noise_seeds.mat, noise_seeds.png and speed_estimates.png in results.\n');
