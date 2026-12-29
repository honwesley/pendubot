clear;
clc;

names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
reference = [2.27, 5.32, 1.88, 1.41];      % MATLAB swing-up times, main README

% The shorter look-ahead changes when fuzzy switches to balance, about 0.16 s sooner than MATLAB.
tolerance = [0.05, 0.05, 0.20, 0.05];
angleLimit = deg2rad(2);
torqueLimit = 3;

passed = 0;

fprintf('\n=== Fast Look-Ahead Swing-Up Validation ===\n');
for k = 1:4

    filename = sprintf( ...
        '/tmp/pendubot_swingup_fast/controller_%d.bin', k-1);

    f = fopen(filename, 'rb');
    assert(f > 0, 'Cannot open simulation file');

    data = fread(f, [7, Inf], 'double').';
    fclose(f);

    assert(size(data,1) == 10001, ...
        'Unexpected number of simulation samples');

    t = data(:,1);
    q = data(:,2:3);
    tau = data(:,6);
    mode = data(:,7);

    % Wrap angles to [-pi, pi]
    q = atan2(sin(q), cos(q));

    % Both angles must remain within 2 degrees
    within = all(abs(q) <= angleLimit, 2);
    lastOutside = find(~within, 1, 'last');

    if isempty(lastOutside)
        settle = 0;
    elseif lastOutside == length(t)
        settle = Inf;
    else
        settle = t(lastOutside + 1);
    end

    err = abs(settle - reference(k));
    peakTorque = max(abs(tau));
    rmsTorque = sqrt(mean(tau(1:end-1).^2));

    success = all(isfinite(data(:))) && ...
              err <= tolerance(k) && ...
              peakTorque <= torqueLimit + 1e-6 && ...
              mode(end) == 1;

    fprintf('\n--- %s ---\n', names{k});
    fprintf('Settling time: %.3f s\n', settle);
    fprintf('MATLAB reference: %.3f s\n', reference(k));
    fprintf('Difference: %.3f s\n', err);
    fprintf('Peak torque: %.6f Nm\n', peakTorque);
    fprintf('RMS torque: %.6f Nm\n', rmsTorque);
    fprintf('Final angles: %.6f, %.6f deg\n', ...
        rad2deg(q(end,1)), rad2deg(q(end,2)));
    fprintf('Final mode: %d\n', mode(end));

    if success
        fprintf('PASS\n');
        passed = passed + 1;
    else
        fprintf('FAIL\n');
    end

end

fprintf('\nTotal passed: %d/4\n', passed);
assert(passed == 4, 'Swing-up validation failed');