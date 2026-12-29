function plot_section8_rl()
%PLOT_SECTION8_RL  Learned controller against the other four in the section 8 tests.
%   Reads rl_section8.mat and the section 8 .mat files. Saves rl_section8.png and rl_recovery_map.png.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
R = load(fullfile(outdir, 'rl_section8.mat'), 'R');  R = R.R;
D = load(fullfile(outdir, 'delay.mat'));  F = load(fullfile(outdir, 'friction.mat'));
W = load(fullfile(outdir, 'wrong_params.mat'));  Q = load(fullfile(outdir, 'comparison_real.mat'));
pick = @(test, runs, f) reshape([R(strcmp({R.test}, test) & strcmp({R.runs}, runs)).(f)], 3, []);

fig = figure('Color', 'w', 'Position', [100 100 1150 820]);
wrong = pick('wrong parameters', 'swing-up', 'total');
wrong5 = pick('wrong parameters', '5 deg start', 'total');
panel(1, D.levels, 2*D.up(:,:,1), 2*pick('delay', 'balance', 'up'), 'Torque delay [ms]', 'Late torque: still up, 50 starts near upright');
panel(2, 1e3*F.levels, 2*F.good(:,:,1), 2*pick('friction', 'balance', 'worked'), 'Dry friction per joint [mN m]', 'Dry friction: settled within 2 deg, 50 starts');
panel(3, W.ranges, 100*W.good(:,:,1)./repmat(W.used, 4, 1), 100*pick('wrong parameters', '5 deg start', 'worked')./wrong5, ...
    'Largest change [%]', 'Wrong parameters: balance from 5 deg');
panel(4, W.ranges, 100*W.good(:,:,2)./repmat(W.used, 4, 1), 100*pick('wrong parameters', 'swing-up', 'worked')./wrong, ...
    'Largest change [%]', 'Wrong parameters: swing-up');
subplot(2,3,5);
b = [Q.goodIdeal(:,1), Q.good(:,1); 100, mean(pick('all at once', '100 starts near upright', 'worked'))];
ideal = load(fullfile(outdir, 'rl_comparison.mat'), 'rlSets');
b(5,1) = mean(sum(~isnan(ideal.rlSets(1).time), 2));
bar(b); grid on; ylim([0 125]);  set(gca, 'XTick', 1:5, 'XTickLabel', {'LQR', 'PID', 'Fuzzy', 'NMPC', 'RL'});
ylabel('Starts [%]'); title('Everything at once: 100 starts near upright'); legend({'Ideal', 'All effects on'}, 'Location', 'northwest');
N = load(fullfile(outdir, 'noise_seeds.mat'));               % controller, estimator, noise, test
rl = pick('noise', '5 deg start', 'worked') + pick('noise', 'pulse', 'worked') + pick('noise', 'swing-up', 'worked');
panel(6, N.noise, 100*reshape(sum(N.count(:,1,:,:), 4), 4, [])/30, 100*rl(:,1:5)/30, 'Angle noise [deg]', ...
    'Noise with the simple speed filter: settled');
print(fig, fullfile(outdir, 'rl_section8.png'), '-dpng', '-r150');

fig = figure('Color', 'w', 'Position', [100 100 1150 340]);
O = load(fullfile(outdir, 'recovery_map.mat'), 'a1', 'a2');
T = R(strcmp({R.test}, 'recovery map'));
for i = 1:3
    subplot(1,3,i);  t = reshape(T(i).time, 21, 21);
    h = imagesc(O.a1, O.a2, t);  set(h, 'AlphaData', double(~isnan(t)));  set(gca, 'YDir', 'normal', 'Color', [0.82 0.82 0.82]);
    caxis([0 2]); h = colorbar; ylabel(h, 'Time [s]');  xlabel('Start q1 [deg]'); ylabel('Start q2, relative [deg]');
    title(sprintf('RL seed %d: saved %.1f%%', i, 100*T(i).worked/T(i).total));
end
print(fig, fullfile(outdir, 'rl_recovery_map.png'), '-dpng', '-r150');

    function panel(k, x, four, rl, xl, ti)
        subplot(2,3,k); hold on; grid on;  style = {'-o', '--s', '-.^', ':d'};
        for n = 1:4, plot(1:numel(x), four(n,:), style{n}, 'LineWidth', 1.6); end
        hh = plot(1:numel(x), rl.', 'k-', 'LineWidth', 1.2);
        set(gca, 'XTick', 1:numel(x), 'XTickLabel', arrayfun(@(a) sprintf('%g', a), x, 'UniformOutput', false));
        axis([0.8 numel(x)+0.2 0 108]); xlabel(xl); ylabel('Runs [%]'); title(ti);
        if k == 1, legend([findline(4); hh(1)], {'LQR', 'PID', 'Fuzzy', 'NMPC', 'RL, 3 seeds'}, 'Location', 'southwest'); end
    end
    function lines4 = findline(count)
        lines4 = flipud(findobj(gca, 'Type', 'line'));  lines4 = lines4(1:count);
    end
end
