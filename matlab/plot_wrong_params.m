function plot_wrong_params()
%PLOT_WRONG_PARAMS  Draw results/wrong_params.png from results/wrong_params.mat, without rerunning 8.5.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
w = load(fullfile(outdir, 'wrong_params.mat'));
ranges = w.ranges;  names = w.names;  good = w.good;  used = w.used;
single = w.single;  nOne = w.nOne;  oneRange = w.oneRange;
ticks = {'len 1', 'len 2', 'm1', 'm2', 'r1', 'r2', 'J1', 'J2', 'friction'};   % l1 and I1 look alike in plots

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
set(gca, 'XTick', 1:9, 'XTickLabel', ticks); ylim([0 105]);
xlabel('The one wrong parameter (r = center of mass, J = inertia)'); ylabel('Swing-ups that worked [%]');
title(sprintf('Swing-up, one parameter within %d%%', oneRange)); legend(names, 'Location', 'southoutside', 'Orientation', 'horizontal');
print(fig, fullfile(outdir, 'wrong_params.png'), '-dpng', '-r150');
end
