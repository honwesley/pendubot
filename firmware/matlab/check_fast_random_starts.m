clear; clc;

here = fileparts(mfilename('fullpath'));
firmwareDir = fullfile(here, '..');

names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
builds = {'float', 'fast', 'medium'};

nRuns = 20;
T = 10;
h = 0.001;
N = round(T/h);
angleLimit = deg2rad(2);

% Same initial states as check_random_starts.m
rng(1, 'twister');

starts = zeros(4, nRuns);

for i = 1:nRuns
    starts(:,i) = [
        pi + 0.6*(rand-0.5);
        0.6*(rand-0.5);
        2*rand-1;
        2*rand-1
    ];
end

settle = nan(4, 3, nRuns);
switches = zeros(4, 3, nRuns);
success = false(4, 3, nRuns);

fprintf('\n=== Randomized Look-Ahead Validation ===\n');

for k = 1:4
    for b = 1:length(builds)

        executable = fullfile(firmwareDir, ...
            'host', ['pendubot_' builds{b}]);

        fprintf('\n--- %s (%s) ---\n', ...
            names{k}, builds{b});

        for i = 1:nRuns

            x = starts(:,i);
            outputFile = [tempname '.bin'];

            cmd = sprintf( ...
                '"%s" sim %d %.17g %.17g %.17g %.17g %.17g "%s"', ...
                executable, k-1, T, ...
                x(1), x(2), x(3), x(4), outputFile);

            [status, msg] = system(cmd);
            assert(status == 0, msg);

            f = fopen(outputFile, 'rb');
            assert(f > 0, 'Cannot open simulation output');

            data = fread(f, [7, Inf], 'double').';
            fclose(f);
            delete(outputFile);

            assert(size(data,1) == N+1, ...
                'Unexpected sample count');

            t = data(:,1);
            q = data(:,2:3);
            tau = data(:,6);
            mode = data(:,7);

            q = atan2(sin(q), cos(q));

            % Match original MATLAB settling-time definition
            outside = any(abs(q(2:end,:)) > angleLimit, 2);
            last = find(outside, 1, 'last');

            if isempty(last)
                st = 0;
            else
                st = t(last+1);
            end

            switches(k,b,i) = sum(diff([0; mode(1:N)]) ~= 0);

            valid = all(isfinite(data(:))) && ...
                max(abs(tau)) <= 3 + 1e-6 && ...
                st <= T - 0.5 && mode(end) == 1;

            success(k,b,i) = valid;

            if valid
                settle(k,b,i) = st;
                result = 'PASS';
            else
                result = 'FAIL';
            end

            fprintf('Run %2d: %s | %.3f s | %d switches\n', ...
                i, result, settle(k,b,i), switches(k,b,i));
        end
    end
end

fprintf('\n=== Summary ===\n');

fprintf('%-8s %-8s %8s %10s %10s %10s\n', ...
    'Control', 'Build', 'Success', ...
    'Median(s)', 'Worst(s)', 'Switches');

for k = 1:4
    for b = 1:length(builds)

        times = squeeze(settle(k,b,:));
        times = times(isfinite(times));

        med = NaN;
        worst = NaN;

        if ~isempty(times)
            med = median(times);
            worst = max(times);
        end

        fprintf('%-8s %-8s %5d/20 %10.3f %10.3f %10.2f\n', ...
            names{k}, builds{b}, ...
            sum(success(k,b,:)), med, worst, ...
            mean(switches(k,b,:)));
    end
end

fprintf('\n=== Regression Check ===\n');

for k = 1:4
    for b = 2:length(builds)

        regressions = sum(success(k,1,:) & ~success(k,b,:));
        improvements = sum(~success(k,1,:) & success(k,b,:));

        fprintf('%-8s %-8s: %d regressions, %d improvements\n', ...
            names{k}, builds{b}, regressions, improvements);
    end
end

save(fullfile(here, 'fast_random_results.mat'), ...
    'starts', 'settle', 'switches', 'success', ...
    'names', 'builds');