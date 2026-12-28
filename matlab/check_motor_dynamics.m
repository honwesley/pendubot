% CHECK_MOTOR_DYNAMICS
% Compare ideal and realistic motor dynamics.
%
% q1: absolute angle from vertically UP.
% q2: relative angle to link 1.
% x = [q1; q2; q1dot; q2dot].

clear;

p = params();
c = controller_params(p);

controllers = {'pid','lqr','fuzzy','nmpc'};
scenarios = {'balance','disturbance','swingup'};

x0s = {p.x0_balance,p.x0_upright,p.x0_hang};
durations = [4 5 10];
disturbances = [0 0.05 0];

results = table();

for i = 1:numel(controllers)
    for j = 1:numel(scenarios)
        for k = 0:1

            kind = controllers{i};
            scenario = scenarios{j};

            x0 = x0s{j};
            T = durations(j);
            d2 = disturbances(j);
            useSwing = (j == 3);

            opt = struct();
            opt.estimator = 'ekf';
            opt.noiseStd = deg2rad(0.1);
            opt.encoderCounts = 8000;
            opt.motorEnabled = logical(k);

            rng(42);

            r = run_case_real(kind,x0,T,d2, ...
                p,p,c,useSwing,opt);

            % Wrap joint angles.
            q = atan2(sin(r.x(1:2,:)), ...
                      cos(r.x(1:2,:)));

            inside = all(abs(q) <= deg2rad(2),1);

            success = isnan(r.tFall) && ...
                all(inside(r.t >= T-0.5));

            % Settling time.
            lastOutside = find(~inside,1,'last');

            if isempty(lastOutside)
                settlingTime = 0;
            elseif lastOutside == numel(r.t)
                settlingTime = NaN;
            else
                settlingTime = r.t(lastOutside+1);
            end

            if j == 2
                settlingTime = max(0,settlingTime-1.1);
                if lastOutside == numel(r.t)
                    settlingTime = NaN;
                end
            end

            torqueRMS = sqrt(mean(r.tau.^2));
            peakTorque = max(abs(r.tau));

            if opt.motorEnabled
                peakCurrent = max(abs(r.current));
                peakVoltage = max(abs(r.voltage));
            else
                peakCurrent = NaN;
                peakVoltage = NaN;
            end

            row = table( ...
                string(kind), ...
                string(scenario), ...
                opt.motorEnabled, ...
                torqueRMS, ...
                peakTorque, ...
                peakCurrent, ...
                peakVoltage, ...
                settlingTime, ...
                success, ...
                'VariableNames',{ ...
                'Controller','Scenario', ...
                'MotorEnabled','TorqueRMS', ...
                'PeakTorque','PeakCurrent', ...
                'PeakVoltage','SettlingTime', ...
                'Success'});

            results = [results; row];

            fprintf(['%s | %s | Motor %d | ' ...
                'Time %.3f | Success %d\n'], ...
                kind,scenario,k,settlingTime,success);

        end
    end

    % Default: no additional current reference limit.
    m.Imax = Inf;
    
end

disp(results);

writetable(results,'motor_dynamics_results.csv');

fprintf('\nMotor dynamics testing completed.\n');