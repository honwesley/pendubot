%TEST_CLOSED_LOOP  Swing-up and balance in Simulink, compared with plain MATLAB.
% Run build_closed_loop_model first. Saves two PNGs in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Pass limits below are test choices.

run(fullfile(fileparts(mfilename('fullpath')), 'init_pendubot.m'));
mdl    = 'pendubot_closed_loop';
outdir = fullfile(simdir, '..', 'results');
load_system(fullfile(simdir, [mdl '.slx']));
fprintf('Mass data: %s\n\n', p.massSource);

x0  = p.x0_hang;
out = sim(mdl, 'StopTime', '8');
t   = out.x_log.Time;
xs  = squeeze(out.x_log.Data);
if size(xs,2) ~= 4, xs = xs.'; end
tau  = out.tau_log.Data(:);
mode = out.mode_log.Data(:);
ang  = atan2(sin(xs(:,1:2)), cos(xs(:,1:2)))*180/pi;      % wrapped to +-180 deg
worst = max(abs(ang), [], 2);

% --- 1. Upright at the end ---
check('Final angle error [deg]', worst(end), 0.1);
% --- 2. Torque limit respected ---
check('Peak torque over the limit [N*m]', max(abs(tau)) - p.tauMax, 1e-9);
% --- 3. Ends in balance mode ---
check('Final mode is balance (0 = yes)', abs(mode(end) - 1), 0.5);

% --- 4. Same motion as plain MATLAB over the first second ---
% Short on purpose: swing-up is so sensitive that later motion can drift apart.
h = p.Ts;  n = round(1/h);  X = zeros(4, n+1);  X(:,1) = x0;  m = 0;
for k = 1:n
    [u, m] = hybrid_controller(X(:,k), m, p, c);
    f  = @(s) pendubot_dynamics(s, u, p);
    k1 = f(X(:,k));  k2 = f(X(:,k) + h/2*k1);  k3 = f(X(:,k) + h/2*k2);  k4 = f(X(:,k) + h*k3);
    X(:,k+1) = X(:,k) + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
check('Simulink vs MATLAB, first 1 s [rad]', max(max(abs(xs(1:n+1,1:2) - X(1:2,:).'))), 1e-3);

last = find(worst > 2, 1, 'last');                        % 2 deg band is a test choice
if last < numel(t)
    fprintf('      Inside 2 deg from t = %.2f s, mode switches %d\n', t(last+1), sum(abs(diff(mode))));
end

% --- Figures ---
fig = figure('Color', 'w');
subplot(3,1,1); plot(t, ang(:,1), '.', t, ang(:,2), '.', 'MarkerSize', 3); grid on;
ylabel('Angle [deg]'); legend('q1', 'q2'); title('Simulink swing-up and balance from hanging');
subplot(3,1,2); plot(out.tau_log.Time, tau, 'LineWidth', 1); grid on; ylabel('Torque [N m]');
subplot(3,1,3); stairs(out.mode_log.Time, mode, 'LineWidth', 1.2); grid on; ylim([-0.1 1.1]);
ylabel('Mode'); xlabel('Time [s]');
print(fig, fullfile(outdir, 'swingup_simulink.png'), '-dpng', '-r150');
print(['-s' mdl], '-dpng', '-r150', fullfile(outdir, 'simulink_closed_loop.png'));

function check(name, value, limit)
    if value < limit, r = 'PASS'; else, r = 'FAIL'; end
    fprintf('%s  %s = %.3g (limit %.3g)\n', r, name, value, limit);
end
