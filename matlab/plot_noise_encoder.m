function plot_noise_encoder(which)
%PLOT_NOISE_ENCODER  Draw the 8.1 and 8.2 figures from the saved results, without rerunning the tests.
%   plot_noise_encoder            draws noise_seeds.png and encoder_limit.png in ../results.
%   plot_noise_encoder('noise')   draws only noise_seeds.png, from noise_seeds.mat.
%   plot_noise_encoder('encoder') draws only encoder_limit.png, from encoder_limit.mat.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

if nargin < 1, which = 'both'; end
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
if ~strcmp(which, 'encoder')
    w = load(fullfile(outdir, 'noise_seeds.mat'));
    draw(w.noise, w.count, w.nSeeds, w.tests, w.names, 'Angle noise [deg]', 'Runs that worked [%]', ...
        'northeast', [1100 650], fullfile(outdir, 'noise_seeds.png'));
end
if ~strcmp(which, 'noise')
    w = load(fullfile(outdir, 'encoder_limit.mat'));
    draw(w.counts, w.count, w.nStart, w.tests, w.names, 'Encoder counts per turn', 'Starts that worked [%]', ...
        'southeast', [1000 650], fullfile(outdir, 'encoder_limit.png'));
end
end

function draw(level, count, total, tests, names, xname, yname, place, sizes, file)
% One row per speed estimate, one column per test. count is controller, estimate, level, test.
estNames = {'Simple filter', 'Kalman filter'};
style = {'-o', '--s', '-.^', ':d'};  marker = [11 8 6 4];   % smaller markers on top, so none is hidden
nT = numel(tests);
fig = figure('Color', 'w', 'Position', [100 100 sizes]);
for e = 1:2
    for s = 1:nT
        subplot(2, nT, nT*(e-1) + s); hold on; grid on;
        for i = 1:4
            plot(level, 100*squeeze(count(i,e,:,s)).'/total, style{i}, 'LineWidth', 1.6, 'MarkerSize', marker(i));
        end
        set(gca, 'XScale', 'log', 'XTick', level, 'XTickLabel', cellstr(num2str(level(:))), 'XMinorGrid', 'off');
        axis([min(level) max(level) 0 105]);
        xlabel(xname); ylabel(yname); title(sprintf('%s: %s', estNames{e}, tests{s}));
        if e == 1 && s == 1, legend(names, 'Location', place); end
    end
end
print(fig, file, '-dpng', '-r150');
fprintf('Saved %s\n', file);
end
