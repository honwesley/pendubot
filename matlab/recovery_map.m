%RECOVERY_MAP  Section 8.6: which starting angles can each controller save?
% Run from the matlab folder. Saves recovery_map.mat, recovery_map.csv and recovery_map.png in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Every start is at rest, balance only, 5 s, no push. The motor cuts out if link 1 passes
% 90 deg (run_case). Grid size and angle ranges are test choices. The ideal arm is used:
% no noise, delay or motor model.

n  = 21;                                                    % points per axis
a1 = linspace(-40, 40, n);  a2 = linspace(-60, 60, n);      % start angles [deg]
T  = 5;
p = params();  c = controller_params(p);
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
fprintf('Mass data: %s\n%d starts per controller. This takes about 5 to 15 minutes.\n', p.massSource, n^2);

time = NaN(n, n, 4);                                        % rows are q2, columns are q1
for i = 1:4
    for j = 1:n
        for k = 1:n
            m = run_metrics(run_case(kinds{i}, [a1(k); a2(j); 0; 0]*pi/180, T, 0, p, p, c, false), 0);
            if m.settle <= T - 0.5, time(j,k,i) = m.settle; end          % must hold 2 deg for 0.5 s
        end
    end
    t = time(:,:,i);
    fprintf('%-6s saved %3d of %d starts (%.1f%%), median %.2f s\n', names{i}, ...
        sum(~isnan(t(:))), n^2, 100*mean(~isnan(t(:))), median(t(~isnan(t))));
    save(fullfile(outdir, 'recovery_map.mat'), 'a1', 'a2', 'time', 'names', 'T');   % after each controller
end

% The equations look the same mirrored left to right, so the maps should too
for i = 1:4
    t = ~isnan(time(:,:,i));  bad = sum(sum(t ~= rot90(t, 2)))/2;
    fprintf('%-6s mirrored starts that disagree: %d pairs\n', names{i}, bad);
end

fid = fopen(fullfile(outdir, 'recovery_map.csv'), 'w');
fprintf(fid, 'start_q1_deg,start_q2_deg,LQR_s,PID_s,Fuzzy_s,NMPC_s\n');
for j = 1:n
    for k = 1:n
        fprintf(fid, '%g,%g,%.4g,%.4g,%.4g,%.4g\n', a1(k), a2(j), time(j,k,:));
    end
end
fclose(fid);

fig = figure('Color', 'w', 'Position', [100 100 1000 860]);
top = max(time(~isnan(time)));                              % same color scale for all four
for i = 1:4
    subplot(2,2,i);  ok = ~isnan(time(:,:,i));
    idx = min(64, 1 + floor(64*time(:,:,i)/top));  idx(~ok) = 65;        % color 65 is gray, for failures
    image(a1, a2, ind2rgb(idx, [parula(64); 0.82 0.82 0.82]));
    set(gca, 'YDir', 'normal');
    caxis([0 top]); colormap(parula(64)); h = colorbar; ylabel(h, 'Time [s]');
    xlabel('Start q1 [deg]'); ylabel('Start q2, relative to link 1 [deg]');
    title(sprintf('%s: saved %.1f%%', names{i}, 100*mean(ok(:))));
end
annotation(fig, 'textbox', [0 0 1 0.04], 'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'String', ...
    'Time to stay within 2 deg. Gray = not saved. Starts at rest, motor cut past 90 deg. Simulation with assumed masses.');
print(fig, fullfile(outdir, 'recovery_map.png'), '-dpng', '-r150');
fprintf('\nSaved recovery_map.png, recovery_map.csv and recovery_map.mat in results.\n');
