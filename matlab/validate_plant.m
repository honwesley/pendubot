%VALIDATE_PLANT  Step 4: checks on the Pendubot plant before any controller.
% Run from the matlab folder. Saves three plots in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Initial angles, durations and pass limits below are test choices, not measurements.

clear; close all;
p   = params();
pf  = p;  pf.b1 = 0;  pf.b2 = 0;      % frictionless copy for energy conservation
opt = odeset('RelTol', 1e-10, 'AbsTol', 1e-10);

here   = fileparts(mfilename('fullpath'));
outdir = fullfile(here, '..', 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end

fprintf('Mass data: %s\n\n', p.massSource);

% --- 1. Equilibria: no motion, no torque, so no acceleration ---
eqErr = max([norm(pendubot_dynamics(p.x0_upright, 0, p)), ...
             norm(pendubot_dynamics(p.x0_hang, 0, p))]);
report('Equilibria residual', eqErr, 1e-10, '');

% --- 2. Energy conservation: tau = 0, no friction, large motion ---
[t2, x2] = ode45(@(t,x) pendubot_dynamics(x, 0, pf), 0:0.005:10, [2; 0.5; 0; 0], opt);
E2 = pendubot_energy(x2', pf);
drift = max(abs(E2 - E2(1)));
report('Energy drift over 10 s, no friction', drift, 1e-6, 'J');

% --- 3. Work balance: with torque and friction, dE = motor work - friction loss ---
% Fifth state integrates the net power put into the arm.
tauf = @(t) 0.3*sin(3*t);
rhs3 = @(t,z) [pendubot_dynamics(z(1:4), tauf(t), p); ...
               tauf(t)*z(3) - p.b1*z(3)^2 - p.b2*z(4)^2];
[~, z3] = ode45(rhs3, 0:0.005:5, [p.x0_hang; 0], opt);
E3 = pendubot_energy(z3(:,1:4)', p);
report('Work balance error over 5 s', max(abs(E3 - E3(1) - z3(:,5)')), 1e-6, 'J');

% --- 4. Stability: small offset from each equilibrium, tau = 0 ---
off = 0.01;                                              % rad on link 1
[t4, xh] = ode45(@(t,x) pendubot_dynamics(x, 0, p), 0:0.005:3, [pi+off; 0; 0; 0], opt);
[~,  xu] = ode45(@(t,x) pendubot_dynamics(x, 0, p), 0:0.005:3, [off; 0; 0; 0], opt);
devH = max(abs(xh(:,1) - pi));
devU = max(abs(xu(:,1)));
report('Hanging: peak link 1 deviation', devH, 0.05, 'rad');
if devU > 1, r = 'PASS'; else, r = 'FAIL'; end
fprintf('%s  Upright: peak link 1 deviation = %.3g rad (must exceed 1, it is unstable)\n', r, devU);

% --- 5. Open-loop fall from near upright, with friction, tau = 0 ---
[t5, x5] = ode45(@(t,x) pendubot_dynamics(x, 0, p), 0:0.005:10, p.x0_balance, opt);
E5 = pendubot_energy(x5', p);
report('Fall test: largest energy increase', max([0, diff(E5)]), 1e-6, 'J');
fprintf('      Fall test energy: %.4f J at start, %.4f J at 10 s\n', E5(1), E5(end));

% --- Plots ---
f1 = figure('Color', 'w');
plot(t2, E2 - E2(1), 'LineWidth', 1.2); grid on;
xlabel('Time [s]'); ylabel('E - E(0) [J]');
title('Energy drift, no torque or friction');
print(f1, fullfile(outdir, 'val_energy.png'), '-dpng', '-r150');

f2 = figure('Color', 'w');
subplot(2,1,1); plot(t4, (xh(:,1)-pi)*180/pi, t4, xh(:,2)*180/pi, 'LineWidth', 1.2); grid on;
ylabel('Angle [deg]'); legend('q1 - 180', 'q2'); title('Released 0.01 rad from hanging');
subplot(2,1,2); plot(t4, xu(:,1)*180/pi, t4, xu(:,2)*180/pi, 'LineWidth', 1.2); grid on;
xlabel('Time [s]'); ylabel('Angle [deg]'); legend('q1', 'q2'); title('Released 0.01 rad from upright');
print(f2, fullfile(outdir, 'val_equilibria.png'), '-dpng', '-r150');

f3 = figure('Color', 'w');
subplot(3,1,1); plot(t5, x5(:,1)*180/pi, t5, x5(:,2)*180/pi, 'LineWidth', 1.2); grid on;
ylabel('Angle [deg]'); legend('q1', 'q2'); title('Open-loop fall from 5 deg, no torque');
subplot(3,1,2); plot(t5, x5(:,3), t5, x5(:,4), 'LineWidth', 1.2); grid on;
ylabel('Rate [rad/s]'); legend('q1dot', 'q2dot');
subplot(3,1,3); plot(t5, E5, 'LineWidth', 1.2); grid on;
xlabel('Time [s]'); ylabel('Energy [J]');
print(f3, fullfile(outdir, 'val_fall.png'), '-dpng', '-r150');

function report(name, value, limit, unit)
    if value < limit, r = 'PASS'; else, r = 'FAIL'; end
    fprintf('%s  %s = %.3g %s (limit %.3g)\n', r, name, value, unit, limit);
end
