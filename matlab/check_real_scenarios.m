% CHECK_REAL_SCENARIOS
% Disturbance rejection and swing-up under encoder noise.
%
% q1: absolute angle from vertically UP.
% q2: relative angle to link 1.
% x = [q1; q2; q1dot; q2dot].

clear;

p = params();
c = controller_params(p);

controllers = {'pid','lqr','fuzzy','nmpc'};
estimators = {'filtered','ekf'};
noiseLevels = [0.02 0.1 0.2 0.5];

scenarios = {'disturbance','swingup'};
initialStates = {p.x0_upright,p.x0_hang};
durations = [5 10];
disturbances = [0.05 0];
swingEnabled = [false true];

results = table();

for s = 1:numel(scenarios)
    for i = 1:numel(controllers)
        for j = 1:numel(estimators)
            for k = 1:numel(noiseLevels)

                kind = controllers{i};
                x0 = initialStates{s};
                T = durations(s);
                d2 = disturbances(s);
                useSwing = swingEnabled(s);

                opt.estimator = estimators{j};
                opt.noiseStd = deg2rad(noiseLevels(k));

                rng(42);

                r = run_case_real(kind,x0,T,d2, ...
                    p,p,c,useSwing,opt);

                % Wrap angles around upright.
                angles = atan2(sin(r.x(1:2,:)), ...
                               cos(r.x(1:2,:)));

                inside = all(abs(angles) ...
                    <= deg2rad(2),1);

                success = isnan(r.tFall) && ...
                    all(inside(r.t >= T-0.5));

                % Evaluate recovery after disturbance.
                if s == 1
                    startTime = 1.1;
                else
                    startTime = 0;
                end

                lastOutside = find( ...
                    ~inside & r.t >= startTime, ...
                    1,'last');

                if isempty(lastOutside)
                    recoveryTime = 0;
                elseif lastOutside == numel(r.t)
                    recoveryTime = NaN;
                else
                    recoveryTime = ...
                        r.t(lastOutside+1)-startTime;
                end

                torqueRMS = sqrt(mean(r.tau.^2));

                saturation = 100*mean( ...
                    abs(r.tau) >= 3-1e-6);

                err = r.x(3:4,1:end-1) ...
                    - r.xhat(3:4,:);

                rmse = sqrt(mean(err.^2,2));

                row = table( ...
                    string(scenarios{s}), ...
                    string(kind), ...
                    string(opt.estimator), ...
                    noiseLevels(k), ...
                    torqueRMS, ...
                    saturation, ...
                    rmse(1), ...
                    rmse(2), ...
                    recoveryTime, ...
                    success, ...
                    'VariableNames',{ ...
                    'Scenario','Controller', ...
                    'Estimator','NoiseDeg', ...
                    'TorqueRMS','SaturationPct', ...
                    'RMSE1','RMSE2', ...
                    'RecoveryTime','Success'});

                results = [results; row];

                fprintf(['%s | %s | %s | %.2f deg' ...
                    ' | Time %.3f | Success %d\n'], ...
                    scenarios{s},kind,opt.estimator, ...
                    noiseLevels(k),recoveryTime,success);

            end
        end
    end
end

disp(results);

writetable(results,'real_scenario_results.csv');

fprintf('\nScenario tests completed.\n');

