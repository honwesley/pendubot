clear;
clc;

here = fileparts(mfilename('fullpath'));
firmwareDir = fullfile(here, '..');

builds = {
    'nmpc_reuse'
    'nmpc_one_iter'
};

nRuns = 20;
T = 10;
h = 0.001;
N = round(T/h);
angleLimit = deg2rad(2);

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

settle = nan(2, nRuns);
rmsTorque = nan(2, nRuns);
switches = zeros(2, nRuns);
success = false(2, nRuns);

for b = 1:2

    executable = fullfile( ...
        firmwareDir, 'host', ...
        ['pendubot_' builds{b}]);

    fprintf('\n=== %s ===\n', builds{b});

    for i = 1:nRuns

        x = starts(:,i);
        outputFile = [tempname '.bin'];

        cmd = sprintf( ...
            '"%s" sim 3 %.17g %.17g %.17g %.17g %.17g "%s"', ...
            executable, T, ...
            x(1), x(2), x(3), x(4), outputFile);

        [status, msg] = system(cmd);
        assert(status == 0, msg);

        f = fopen(outputFile, 'rb');
        assert(f > 0);

        data = fread(f, [7, Inf], 'double').';
        fclose(f);
        delete(outputFile);

        assert(size(data,1) == N+1);

        t = data(:,1);
        q = data(:,2:3);
        tau = data(:,6);
        mode = data(:,7);

        q = atan2(sin(q), cos(q));

        outside = any(abs(q(2:end,:)) > angleLimit, 2);
        last = find(outside, 1, 'last');

        if isempty(last)
            st = 0;
        else
            st = t(last+1);
        end

        switches(b,i) = sum(diff([0; mode(1:N)]) ~= 0);

        rmsTorque(b,i) = sqrt(mean(tau(1:N).^2));

        success(b,i) = all(isfinite(data(:))) ...
            && max(abs(tau)) <= 3 + 1e-6 ...
            && st <= T - 0.5 ...
            && mode(end) == 1;

        if success(b,i)
            settle(b,i) = st;
            result = 'PASS';
        else
            result = 'FAIL';
        end

        fprintf('Run %2d: %s | %.3f s | %.4f Nm | %d switches\n', ...
            i, result, settle(b,i), ...
            rmsTorque(b,i), switches(b,i));
    end
end

fprintf('\n=== Summary ===\n');

for b = 1:2

    fprintf('\n%s\n', builds{b});
    fprintf('Success: %d/%d\n', sum(success(b,:)), nRuns);
    fprintf('Median settling: %.3f s\n', ...
        median(settle(b,:), 'omitnan'));
    fprintf('Worst settling: %.3f s\n', ...
        max(settle(b,:), [], 'omitnan'));
    fprintf('Mean RMS torque: %.6f Nm\n', ...
        mean(rmsTorque(b,:)));
    fprintf('Mean switches: %.2f\n', ...
        mean(switches(b,:)));
end

regressions = sum(success(1,:) & ~success(2,:));
improvements = sum(~success(1,:) & success(2,:));

fprintf('\n=== Regression Check ===\n');
fprintf('Regressions: %d\n', regressions);
fprintf('Improvements: %d\n', improvements);

save(fullfile(here, 'nmpc_iteration_results.mat'), ...
    'starts', 'settle', 'rmsTorque', ...
    'switches', 'success', 'builds');