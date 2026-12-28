%TEST_SIMSCAPE  Section 11.1: compare the Simscape model with the project's equations.
% Run build_simscape_model first. Saves simscape_fall.png, simscape_swingup.png and
% simscape_check.csv in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Pass limits below are test choices.

run(fullfile(fileparts(mfilename('fullpath')), 'init_pendubot.m'));
addpath(fullfile(simdir, '..', 'cad', 'step', 'simscape'));
mdl    = 'pendubot_simscape';
outdir = fullfile(simdir, '..', 'results');
load_system(fullfile(simdir, [mdl '.slx']));
set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'off');
wrap = @(a) atan2(sin(a), cos(a));
res  = cell(0, 3);

% --- 1. Two second fall, motor off, with both sets of masses ---
opt  = odeset('RelTol', 1e-11, 'AbsTol', 1e-12);
sets = {params(), params_cad()};  names = {'solid bar', 'CAD estimate'};
fig  = figure('Color', 'w');
for i = 1:2
    ps  = sets{i};
    [ts, xs] = simscape_run(mdl, ps, controller_params(ps), [0.3; 0.2; 0; 0], 0, 2);
    [~, xe]  = ode45(@(t,x) pendubot_dynamics(x, 0, ps), ts, [0.3; 0.2; 0; 0], opt);
    err = max(max(abs(wrap(xs(:,1:2) - xe(:,1:2)))));
    res(end+1,:) = check(['Fall, ' names{i} ' masses: largest angle difference [rad]'], err, 1e-4); %#ok<SAGROW>
    subplot(2,1,i);
    plot(ts, xe(:,1:2)*180/pi, 'LineWidth', 3); hold on; grid on;
    plot(ts, xs(:,1:2)*180/pi, 'k--', 'LineWidth', 1);
    ylabel('Angle [deg]'); title(sprintf('2 s fall, %s masses: largest difference %.2g rad', names{i}, err));
    legend('q1, equations', 'q2, equations', 'Simscape', 'Location', 'best');
end
xlabel('Time [s]');
print(fig, fullfile(outdir, 'simscape_fall.png'), '-dpng', '-r150');

% --- 2. Swing-up from hanging with LQR, 10 s ---
p = params();  c = controller_params(p);                        % the runs above changed them
[ts, xs, tau, mode] = simscape_run(mdl, p, c, p.x0_hang, 1, 10);
r  = run_case('lqr', p.x0_hang, 10, 0, p, p, c, true);          % plain MATLAB, same test
ms = run_metrics(struct('t', ts.', 'x', xs.', 'tau', tau.', 'cpu', 0), 0);
mr = run_metrics(r, 0);
ang = wrap(xs(:,1:2))*180/pi;
res(end+1,:) = check('Swing-up: final angle error [deg]', max(abs(ang(end,:))), 0.1);
res(end+1,:) = check('Swing-up: torque over the limit [N*m]', max(abs(tau)) - p.tauMax, 1e-9);
res(end+1,:) = check('Swing-up: final mode is balance (0 = yes)', abs(mode(end) - 1), 0.5);
n = round(1/p.Ts) + 1;                                          % short, as in test_closed_loop
res(end+1,:) = check('Swing-up: Simscape vs MATLAB, first 1 s [rad]', max(max(abs(wrap(xs(1:n,1:2) - r.x(1:2,1:n).')))), 1e-3);
res(end+1,:) = check('Swing-up: difference in time to stay within 2 deg [s]', abs(ms.settle - mr.settle), 0.02);
fprintf('      Within 2 deg from %.3f s in Simscape, %.3f s in plain MATLAB\n', ms.settle, mr.settle);
fprintf('      Peak torque %.3f and %.3f N*m\n', ms.tauPeak, mr.tauPeak);

fig = figure('Color', 'w');
subplot(2,1,1); plot(r.t, wrap(r.x(1:2,:)).'*180/pi, 'LineWidth', 3); hold on; grid on;
plot(ts, ang, 'k--', 'LineWidth', 1); ylabel('Angle [deg]');
legend('q1, MATLAB', 'q2, MATLAB', 'Simscape'); title('LQR swing-up from hanging, Simscape and plain MATLAB');
subplot(2,1,2); plot(ts, tau, 'LineWidth', 1); grid on; ylabel('Torque [N m]'); xlabel('Time [s]');
print(fig, fullfile(outdir, 'simscape_swingup.png'), '-dpng', '-r150');

fid = fopen(fullfile(outdir, 'simscape_check.csv'), 'w');
fprintf(fid, 'check,value,limit\n');
for i = 1:size(res, 1), fprintf(fid, '"%s",%.4g,%.4g\n', res{i,:}); end
fprintf(fid, '"Swing-up: time to stay within 2 deg, Simscape [s]",%.4g,\n', ms.settle);
fprintf(fid, '"Swing-up: time to stay within 2 deg, plain MATLAB [s]",%.4g,\n', mr.settle);
fclose(fid);

function [t, x, tau, mode] = simscape_run(mdl, p, c, x0, motorOn, T)
% The model reads its values from the base workspace.
v = struct('p', p, 'c', c, 'x0', x0, 'motorOn', motorOn);
f = fieldnames(v);
for k = 1:numel(f), assignin('base', f{k}, v.(f{k})); end
out = sim(mdl, 'StopTime', num2str(T));
t = out.x_log.Time(:);
x = squeeze(out.x_log.Data);  if size(x, 2) ~= 4, x = x.'; end
tau = out.tau_log.Data(:);  mode = out.mode_log.Data(:);
end

function row = check(name, value, limit)
if value < limit, s = 'PASS'; else, s = 'FAIL'; end
fprintf('%s  %s = %.3g (limit %.3g)\n', s, name, value, limit);
row = {name, value, limit};
end
