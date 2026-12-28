%CHECK_MOTOR_SEEDS  Section 8.2: motor model with rotor inertia and both back-EMF values.
% Run from the matlab folder. Saves motor_seeds.csv, motor_seeds.mat and motor_seeds.png
% in ../results. Designed and simulated, not built.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Example motor: Anaheim Automation BLY343D-48V-1000, sheet L010350, not bought. The sheet's
% back-EMF (0.210 V*s/rad) and torque constant (0.320 N*m/A) disagree, so both are tried as ke.
% The rotor inertia is added to the plant, and the controllers know about it.
% 8000 counts per turn is the example encoder, Omron E6B2-CWZ1X.
% ASSUMPTIONS, all test choices: 0.1 deg of angle noise, number of noise patterns, run
% lengths and the 2 deg band. The Kalman filter is given the exact torque and plant.

clear time volts amps n t
Jrotor = 1.60e-4;                                           % rotor inertia, sheet L010350 [kg*m^2]
ke     = [NaN 0.210 0.320];                                 % NaN means the ideal motor [V*s/rad]
label  = {'Ideal motor', 'Motor, ke 0.210', 'Motor, ke 0.320'};
nSeeds = 20;                                                % noise patterns per case
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
tests  = {'5 deg start', 'Swing-up'};      T = [5 10];
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
p = params();  mp = motor_params();
time = NaN(3, 4, 2, nSeeds);  volts = NaN(3, 4, 2, nSeeds);  amps = NaN(3, 4, 2, nSeeds);
fprintf('Mass data: %s\nA run works if both angles stay within 2 deg for the last 0.5 s.\n', p.massSource);
fprintf('This may take 10 minutes or more.\n\n');

fid = fopen(fullfile(outdir, 'motor_seeds.csv'), 'w');
fprintf(fid, 'motor,controller,test,worked,patterns,fastest_s,median_s,slowest_s,peak_voltage_V,peak_current_A\n');
fprintf('%-16s %-6s %-12s %8s %9s %8s %9s %8s %8s\n', '', '', '', 'Worked', 'Fastest', 'Median', 'Slowest', 'Peak V', 'Peak A');
for j = 1:3
    pm = p;
    opt = struct('estimator', 'ekf', 'noiseStd', 0.1*pi/180, 'encoderCounts', 8000);
    if j > 1
        pm.a = p.a + Jrotor;                                % the motor drives joint 1 directly
        opt.motorEnabled = true;  opt.motorKe = ke(j);
    end
    c = controller_params(pm);                              % LQR gains follow the new inertia
    for i = 1:4
        for s = 1:2
            x0 = p.x0_balance;
            if s == 2, x0 = p.x0_hang; end
            for k = 1:nSeeds
                rng(k);                                     % same patterns for every case
                r = run_case_real(kinds{i}, x0, T(s), 0, pm, pm, c, s == 2, opt);
                m = run_metrics(r, 0);
                if m.settle <= T(s) - 0.5, time(j,i,s,k) = m.settle; end
                if j > 1
                    volts(j,i,s,k) = max(abs(r.voltage));  amps(j,i,s,k) = max(abs(r.current));
                end
            end
            t = squeeze(time(j,i,s,:));  t = t(~isnan(t));  n = numel(t);
            if n == 0, t = NaN; end
            row = [min(t) median(t) max(t) max(volts(j,i,s,:)) max(amps(j,i,s,:))];
            fprintf('%-16s %-6s %-12s %5d/%-2d %7.2f s %6.2f s %7.2f s %8.2f %8.2f\n', ...
                label{j}, names{i}, tests{s}, n, nSeeds, row);
            fprintf(fid, '%s,%s,%s,%d,%d,%.4g,%.4g,%.4g,%.4g,%.4g\n', strrep(label{j}, ',', ''), ...
                names{i}, tests{s}, n, nSeeds, row);
        end
    end
end
fclose(fid);
fprintf('\nVoltage limit: %g V. Highest voltage used: %.2f V.\n', mp.Vmax, max(volts(:)));
save(fullfile(outdir, 'motor_seeds.mat'), 'ke', 'Jrotor', 'nSeeds', 'label', 'names', 'tests', 'time', 'volts', 'amps');

fig = figure('Color', 'w', 'Position', [100 100 1000 420]);  % every run is one dot
colors = [0.5 0.5 0.5; 0 0.45 0.74; 0.85 0.33 0.10];
for s = 1:2
    subplot(1,2,s); hold on; grid on;  clear h
    for j = 1:3
        for i = 1:4
            h(j) = plot(i + 0.22*(j-2) + 0.06*linspace(-1, 1, nSeeds), squeeze(time(j,i,s,:)).', ...
                'o', 'Color', colors(j,:), 'MarkerFaceColor', colors(j,:), 'MarkerSize', 4);
        end
    end
    set(gca, 'XTick', 1:4, 'XTickLabel', names);  xlim([0.5 4.5]);
    ylabel('Time to stay within 2 deg [s]');  title(sprintf('%s, failed runs not shown', tests{s}));
    legend(h, label, 'Location', 'best');
end
print(fig, fullfile(outdir, 'motor_seeds.png'), '-dpng', '-r150');
fprintf('Saved motor_seeds.csv, motor_seeds.mat and motor_seeds.png in results.\n');
