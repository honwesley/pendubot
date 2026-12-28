%CHECK_ENCODER_LIMIT  Section 8.2: the coarsest encoder each controller can use.
% Run from the matlab folder. Saves encoder_limit.csv, encoder_limit.mat and encoder_limit.png
% in ../results. Designed and simulated, not built.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Encoder rounding repeats exactly, so this uses several starts instead of noise patterns.
% ASSUMPTIONS, all test choices: encoder sizes, start ranges, number of starts, run lengths
% and the 2 deg band. Both joints use the same encoder, already zeroed. No added noise and
% no motor model. 8000 counts is the example encoder, Omron E6B2-CWZ1X (2000 P/R, times 4).
% The Kalman filter is given the exact torque and the exact plant parameters.

clear time count n word t
counts = [2.^(6:10) 8000];                                  % counts per turn
nStart = 10;
p = params();  c = controller_params(p);
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
ests   = {'filtered', 'ekf'};              estNames = {'Simple filter', 'Kalman filter'};
tests  = {'Balance', 'Swing-up'};          T = [5 10];
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
g = 1.1673039782614187;                                     % same start formula as section 6.1
spread = @(n, range) repmat(range, 1, n).*(2*mod(0.5 + g.^(-(1:4).')*(1:n), 1) - 1);
X{1} = spread(nStart, [5*pi/180; 5*pi/180; 0.2; 0.2]);      % near upright [rad, rad, rad/s, rad/s]
X{2} = spread(nStart, [0.3; 0.3; 1; 1]) + repmat([pi;0;0;0], 1, nStart);   % near hanging
nC = numel(counts);
time = NaN(4, 2, nC, 2, nStart);                            % time to stay within 2 deg [s]
fprintf('Mass data: %s\nA run works if both angles stay within 2 deg for the last 0.5 s.\n', p.massSource);
fprintf('This may take 10 minutes or more.\n\n');

fid = fopen(fullfile(outdir, 'encoder_limit.csv'), 'w');
fprintf(fid, 'estimator,counts_per_turn,step_deg,controller,test,worked,starts,median_s,slowest_s\n');
fprintf('%-14s %-7s %-9s %-6s %10s %11s\n', 'Speed from', 'Counts', 'Step', '', tests{:});
for e = 1:2
    for j = 1:nC
        opt = struct('estimator', ests{e}, 'encoderCounts', counts(j));
        for i = 1:4
            for s = 1:2
                for k = 1:nStart
                    r = run_case_real(kinds{i}, X{s}(:,k), T(s), 0, p, p, c, s == 2, opt);
                    m = run_metrics(r, 0);
                    if m.settle <= T(s) - 0.5, time(i,e,j,s,k) = m.settle; end
                end
                t = squeeze(time(i,e,j,s,:));  t = t(~isnan(t));  n(s) = numel(t); %#ok<SAGROW>
                if isempty(t), t = NaN; end
                fprintf(fid, '%s,%d,%.4g,%s,%s,%d,%d,%.4g,%.4g\n', ests{e}, counts(j), 360/counts(j), ...
                    names{i}, tests{s}, n(s), nStart, median(t), max(t));
            end
            fprintf('%-14s %-7d %5.3f deg %-6s %7d/%-2d %8d/%-2d\n', estNames{e}, counts(j), ...
                360/counts(j), names{i}, n(1), nStart, n(2), nStart);
        end
    end
end
fclose(fid);
count = sum(~isnan(time), 5);                               % controller, estimator, encoder, test

fprintf('\nFewest counts per turn where every run worked, with all finer encoders working too\n');
for s = 1:2
    fprintf('%s\n%-6s %15s %15s\n', tests{s}, '', estNames{:});
    for i = 1:4
        for e = 1:2
            good = squeeze(count(i,e,:,s) == nStart);
            first = find([true; ~good(:)], 1, 'last');      % first encoder after the last failure
            if first > nC, word{e} = sprintf('over %d', counts(end)); %#ok<SAGROW>
            elseif first == 1, word{e} = sprintf('%d or fewer', counts(1)); %#ok<SAGROW>
            else, word{e} = sprintf('%d', counts(first)); end %#ok<SAGROW>
        end
        fprintf('%-6s %15s %15s\n', names{i}, word{:});
    end
end
save(fullfile(outdir, 'encoder_limit.mat'), 'counts', 'nStart', 'names', 'ests', 'tests', 'time', 'count');

fig = figure('Color', 'w', 'Position', [100 100 1000 650]);
for e = 1:2
    for s = 1:2
        subplot(2, 2, 2*(e-1) + s);
        semilogx(counts, 100*squeeze(count(:,e,:,s)).'/nStart, '-o', 'LineWidth', 1.6); grid on;
        axis([min(counts) max(counts) 0 105]); set(gca, 'XTick', counts, 'XTickLabel', cellstr(num2str(counts(:))));
        xlabel('Encoder counts per turn'); ylabel('Starts that worked [%]');
        title(sprintf('%s: %s', estNames{e}, tests{s}));
        if e == 1 && s == 1, legend(names, 'Location', 'southeast'); end
    end
end
print(fig, fullfile(outdir, 'encoder_limit.png'), '-dpng', '-r150');
fprintf('\nSaved encoder_limit.csv, encoder_limit.mat and encoder_limit.png in results.\n');
