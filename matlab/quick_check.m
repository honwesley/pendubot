%QUICK_CHECK  Does the project work on this computer? Takes about a minute.
% Run from the matlab folder. Changes no files in the repo.
% Compares a few runs with the results from the original computer (MATLAB R2026b).
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

here = fileparts(mfilename('fullpath'));
if ~exist('lqr', 'file'), error('Control System Toolbox is missing.'); end
p = params();  c = controller_params(p);  d2 = 0;
fprintf('Mass data: %s\nTorque limit: %g N*m (assumption)\n\n', p.massSource, p.tauMax);
passed = 0;  total = 0;

% --- 1. Plant: energy stays constant with no friction and no torque ---
pf = p;  pf.b1 = 0;  pf.b2 = 0;
opt = odeset('RelTol', 1e-10, 'AbsTol', 1e-10);
[~, xs] = ode45(@(t,x) pendubot_dynamics(x, 0, pf), [0 5], [2; 0.5; 0; 0], opt);
E = pendubot_energy(xs.', pf);
ok = max(abs(E - E(1))) < 1e-6;  total = total + 1;  passed = passed + ok;
words = {'FAIL', 'PASS'};
fprintf('%s  Energy drift %.2g J (limit 1e-06)\n', words{ok+1}, max(abs(E - E(1))));

% --- 2. Controllers: time to stay within 2 deg ---
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};
tests  = {'5 deg start', 'Swing-up'};
starts = {p.x0_balance, p.x0_hang};  T = [4 7];
expect = [0.88 2.47 0.92 0.88; 2.27 5.32 1.88 1.41];        % from the original computer [s]
for j = 1:2
    for i = 1:4
        r = run_case(kinds{i}, starts{j}, T(j), 0, p, p, c, j == 2);
        m = run_metrics(r, 0);
        ok = abs(m.settle - expect(j,i)) < 0.02;  total = total + 1;  passed = passed + ok;
        fprintf('%s  %-11s %-5s %.2f s, expected %.2f s\n', words{ok+1}, tests{j}, kinds{i}, m.settle, expect(j,i));
    end
end

% --- 3. Simulink: swing-up in the saved model ---
if ~exist('sim', 'file') && ~exist('sim', 'builtin')
    fprintf('SKIP  Simulink is not installed\n');
else
    total = total + 1;
    try
        addpath(fullfile(here, '..', 'simulink'));
        load_system(fullfile(here, '..', 'simulink', 'pendubot_closed_loop.slx'));
        x0  = p.x0_hang;
        out = sim('pendubot_closed_loop', 'StopTime', '4');
        xs  = squeeze(out.x_log.Data);
        if size(xs, 2) ~= 4, xs = xs.'; end
        s = struct('t', out.x_log.Time(:).', 'x', xs.', 'tau', out.tau_log.Data(:).', 'cpu', 0);
        m = run_metrics(s, 0);
        ok = abs(m.settle - expect(2,1)) < 0.02;  passed = passed + ok;
        fprintf('%s  Simulink    lqr   %.2f s, expected %.2f s\n', words{ok+1}, m.settle, expect(2,1));
    catch err
        fprintf('FAIL  Simulink: %s\n', err.message);
        fprintf('      On a release older than R2026b, rebuild both models from the simulink folder:\n');
        fprintf('      build_plant_model(true); build_closed_loop_model(true)\n');
    end
end
fprintf('\n%d of %d checks passed.\n', passed, total);
