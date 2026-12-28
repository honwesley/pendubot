% CHECK_NOISE_SWEEP
% Compare all four controllers under encoder noise.
%
% q1: absolute angle from vertically UP.
% q2: relative angle to link 1.
% x = [q1; q2; q1dot; q2dot].

clear;
p = params();
c = controller_params(p);

controllers = {'pid','lqr','fuzzy','nmpc'};
estimators = {'filtered','ekf'};

% Assumed encoder noise levels in degrees.
noiseLevels = [0.02 0.05 0.1 0.2 0.5 1.0];

x0 = p.x0_balance;
T = 4;
d2 = 0;
useSwing = false;

results = table();

for i = 1:numel(controllers)
    for j = 1:numel(estimators)
        for k = 1:numel(noiseLevels)

            kind = controllers{i};

            opt.estimator = estimators{j};
            opt.noiseStd = deg2rad(noiseLevels(k));

            rng(42);

            r = run_case_real(kind, x0, T, d2, ...
                p, p, c, useSwing, opt);

            % Control effort.
            torqueRMS = sqrt(mean(r.tau.^2));

            saturation = 100 * ...
                mean(abs(r.tau) >= 3-1e-6);

            % Velocity estimation accuracy.
            err = r.x(3:4,1:end-1) ...
                - r.xhat(3:4,:);

            rmse = sqrt(mean(err.^2,2));

            % Check whether both joints settle within 2 deg.
            inside = all(abs(r.x(1:2,:)) ...
                <= deg2rad(2), 1);

            lastOutside = find(~inside,1,'last');

            if isempty(lastOutside)
                settlingTime = 0;
            elseif lastOutside == numel(r.t)
                settlingTime = NaN;
            else
                settlingTime = r.t(lastOutside+1);
            end

            % Success: no fall and within 2 deg
            % throughout the final 0.5 seconds.
            success = isnan(r.tFall) && ...
                all(inside(r.t >= T-0.5));

            row = table( ...
                string(kind), ...
                string(opt.estimator), ...
                noiseLevels(k), ...
                torqueRMS, ...
                saturation, ...
                rmse(1), ...
                rmse(2), ...
                settlingTime, ...
                success, ...
                'VariableNames', { ...
                'Controller','Estimator','NoiseDeg', ...
                'TorqueRMS','SaturationPct', ...
                'RMSE1','RMSE2','SettlingTime', ...
                'Success'});

            results = [results; row];

            fprintf(['%s | %s | %.2f deg | ' ...
                'RMS %.3f Nm | Success %d\n'], ...
                kind, opt.estimator, ...
                noiseLevels(k), torqueRMS, success);
        end
    end
end

disp(results);

writetable(results,'noise_sweep_results.csv');

fprintf('\nNoise sweep completed.\n');