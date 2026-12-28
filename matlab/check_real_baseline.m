% CHECK_REAL_BASELINE
% Verify that realistic simulation matches the original
% when all realistic effects are disabled.
%
% SIGN AND STATE CONVENTION
% q1: absolute angle from vertically UP.
% q2: relative angle to link 1.
% x = [q1; q2; q1dot; q2dot].
% Upright: zeros. Hanging: q1 = pi.

p = params();
c = controller_params(p);

kind = 'pid';
x0 = p.x0_balance;
T = 4;
d2 = 0;
useSwing = false;

opt = struct();

% Original simulation
r_original = run_case(kind, x0, T, d2, ...
    p, p, c, useSwing);

% Our new simulation
r_real = run_case_real(kind, x0, T, d2, ...
    p, p, c, useSwing, opt);

% Calculate differences
stateError = max(abs(r_original.x - r_real.x), [], 'all');
torqueError = max(abs(r_original.tau - r_real.tau));

fprintf('Maximum state difference: %.12g\n', stateError);
fprintf('Maximum torque difference: %.12g\n', torqueError);

% Verify exact equivalence
assert(isequal(r_original.t, r_real.t));
assert(isequal(r_original.x, r_real.x));
assert(isequal(r_original.tau, r_real.tau));
assert(isequal(r_original.mode, r_real.mode));
assert(isequaln(r_original.tFall, r_real.tFall));

fprintf('PASS: Baseline simulations match exactly.\n');