clear;
clc;

here = fileparts(mfilename('fullpath'));
firmwareDir = fullfile(here, '..');
referenceDir = fullfile(firmwareDir, 'compare_with_octave');

kinds = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
builds = {'double', 'float'};
counts = [1000, 1000, 1000, 240];

floatTol = [1e-4, 1e-4, 1e-4, 0.03];
doubleTol = 1e-8;

% NMPC in single precision: near some states a tiny change makes the optimizer pick a different
% plan. The double version does the same when its input changes by one part in a million. So a few
% states can differ by much more than rounding, and the limit applies to 97% of the states.
floatShare = [1, 1, 1, 0.97];

passed = 0;
total = 8;

fprintf('\n=== MATLAB vs C Controller Validation ===\n');

for k = 1:4

    inputFile = fullfile(referenceDir, sprintf('in%d.bin', k));
    refFile = fullfile(referenceDir, sprintf('ref%d.bin', k));

    f = fopen(refFile, 'rb');
    assert(f > 0, 'Cannot open reference file');
    ref = fread(f, [2, Inf], 'double');
    fclose(f);

    assert(size(ref, 2) == counts(k), ...
        'Incorrect reference count');

    for b = 1:2

        build = builds{b};

        executable = fullfile(firmwareDir, 'host', ...
            ['pendubot_' build]);

        outputFile = [tempname '.bin'];

        cmd = sprintf('"%s" replay "%s" "%s"', ...
            executable, inputFile, outputFile);

        [status, msg] = system(cmd);
        assert(status == 0, msg);

        f = fopen(outputFile, 'rb');
        assert(f > 0, 'Cannot open C output');
        out = fread(f, [2, Inf], 'double');
        fclose(f);

        delete(outputFile);

        assert(isequal(size(out), size(ref)), ...
            'Output dimensions do not match');

        err = abs(out(1,:) - ref(1,:));
        maxError = max(err);
        meanError = mean(err);

        modeMismatch = sum(out(2,:) ~= ref(2,:));

        if strcmp(build, 'double')
            tol = doubleTol;
            share = 1;
        else
            tol = floatTol(k);
            share = floatShare(k);
        end

        success = all(isfinite(out(:))) && ...
                  all(isfinite(ref(:))) && ...
                  mean(err <= tol) >= share && ...
                  modeMismatch == 0;

        fprintf('\n--- %s (%s) ---\n', kinds{k}, build);
        fprintf('States: %d\n', size(out,2));
        fprintf('Maximum error: %.8e Nm\n', maxError);
        fprintf('Mean error: %.8e Nm\n', meanError);
        fprintf('Tolerance: %.8e Nm, for at least %g%% of states\n', tol, 100*share);
        fprintf('States over it: %d\n', sum(err > tol));
        fprintf('Mode mismatches: %d\n', modeMismatch);

        if success
            fprintf('PASS\n');
            passed = passed + 1;
        else
            fprintf('FAIL\n');
        end

    end
end

fprintf('\nTotal passed: %d/%d\n', passed, total);

assert(passed == total, 'Controller validation failed');