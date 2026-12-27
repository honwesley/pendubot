%TEST_SIMULINK_PLANT  Step 5: does the Simulink plant match the validated .m plant?
% Run build_plant_model first. Saves two PNGs in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Pass limits below are test choices.

run(fullfile(fileparts(mfilename('fullpath')), 'init_pendubot.m'));
mdl    = 'pendubot_plant';
outdir = fullfile(simdir, '..', 'results');
load_system(fullfile(simdir, [mdl '.slx']));
fprintf('Mass data: %s\n\n', p.massSource);

% --- 1. Fall from 5 deg, tau = 0, compared with ode45 on pendubot_dynamics ---
% Short run on purpose: the free fall is so sensitive that long runs drift apart.
x0 = p.x0_balance;  tau_test = 0;
out = sim(mdl, 'StopTime', '2');
t   = out.x_log.Time;
xs  = squeeze(out.x_log.Data);
if size(xs,2) ~= 4, xs = xs.'; end
opt = odeset('RelTol', 1e-10, 'AbsTol', 1e-10);
[~, xr] = ode45(@(t,x) pendubot_dynamics(x, 0, p), t, x0, opt);
e1 = max(max(abs(xs(:,1:2) - xr(:,1:2))));
if e1 < 1e-3, r = 'PASS'; else, r = 'FAIL'; end
fprintf('%s  Fall, Simulink vs ode45: max angle difference = %.3g rad (limit 0.001)\n', r, e1);

% --- 2. Energy block agrees with pendubot_energy ---
e2 = max(abs(squeeze(out.E_log.Data(:)) - pendubot_energy(xs.', p).'));
if e2 < 1e-9, r = 'PASS'; else, r = 'FAIL'; end
fprintf('%s  Energy block difference = %.3g J (limit 1e-09)\n', r, e2);

% --- 3. Torque limit: ask for 10 N*m, the plant must get p.tauMax ---
tau_test = 10;
out3 = sim(mdl, 'StopTime', '0.1');
tmax = max(abs(out3.tau_log.Data(:)));
if abs(tmax - p.tauMax) < 1e-12, r = 'PASS'; else, r = 'FAIL'; end
fprintf('%s  Torque limit: asked for 10, applied %.3g N*m\n', r, tmax);
tau_test = 0;

% --- Figures ---
f = figure('Color', 'w');
plot(t, xs(:,1)*180/pi, t, xs(:,2)*180/pi, 'LineWidth', 1.5); hold on;
plot(t, xr(:,1)*180/pi, 'k--', t, xr(:,2)*180/pi, 'k--'); grid on;
xlabel('Time [s]'); ylabel('Angle [deg]');
legend('q1 Simulink', 'q2 Simulink', 'ode45', 'Location', 'best');
title('Open-loop fall: Simulink vs ode45');
print(f, fullfile(outdir, 'sim_vs_ode45.png'), '-dpng', '-r150');
print(['-s' mdl], '-dpng', '-r150', fullfile(outdir, 'simulink_plant.png'));
