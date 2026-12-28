% CHECK_ENCODER_RESOLUTION
% Compare encoder resolutions across all four controllers.
%
% q1: absolute angle from vertically UP.
% q2: relative angle to link 1.
% x = [q1; q2; q1dot; q2dot].

clear;

p = params();
c = controller_params(p);

controllers = {'pid','lqr','fuzzy','nmpc'};
estimators = {'filtered','ekf'};

% Assumed encoder resolutions, plus proposed 8000-count encoder.
counts = [1024 4096 8000 16384];

x0 = p.x0_balance;
T = 4;
d2 = 0;
useSwing = false;

results = table();

for i = 1:numel(controllers)
    for j = 1:numel(estimators)
        for k = 1:numel(counts)

            kind = controllers{i};

            opt.estimator = estimators{j};
            opt.encoderCounts = counts(k);

            % Isolate quantization from Gaussian noise.
            opt.noiseStd = 0;

            rng(42);

            r = run_case_real(kind,x0,T,d2, ...
                p,p,c,useSwing,opt);

            resolutionDeg = 360/counts(k);

            torqueRMS = sqrt(mean(r.tau.^2));

            saturation = 100*mean( ...
                abs(r.tau) >= 3-1e-6);

            err = r.x(3:4,1:end-1) ...
                - r.xhat(3:4,:);

            rmse = sqrt(mean(err.^2,2));

            inside = all(abs(r.x(1:2,:)) ...
                <= deg2rad(2),1);

            success = isnan(r.tFall) && ...
                all(inside(r.t >= T-0.5));

            row = table( ...
                string(kind), ...
                string(opt.estimator), ...
                counts(k), ...
                resolutionDeg, ...
                torqueRMS, ...
                saturation, ...
                rmse(1), ...
                rmse(2), ...
                success, ...
                'VariableNames',{ ...
                'Controller','Estimator', ...
                'EncoderCounts','ResolutionDeg', ...
                'TorqueRMS','SaturationPct', ...
                'RMSE1','RMSE2','Success'});

            results = [results; row];

            fprintf(['%s | %s | %d counts | ' ...
                'RMS %.3f Nm | Success %d\n'], ...
                kind,opt.estimator,counts(k), ...
                torqueRMS,success);

        end
    end
end

disp(results);

writetable(results,'encoder_resolution_results.csv');

fprintf('\nEncoder resolution sweep completed.\n');