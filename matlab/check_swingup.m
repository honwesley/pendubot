%CHECK_SWINGUP  Swing-up and balance from hanging, in plain MATLAB (no Simulink).
% Run from the matlab folder. Saves ../results/swingup_matlab.png.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

p = params();
c = controller_params(p);
h = p.Ts;  N = round(8/h);  t = (0:N)*h;
X = zeros(4, N+1);  X(:,1) = p.x0_hang;
U = zeros(1, N);  mode = zeros(1, N+1);

for k = 1:N                                   % torque held constant over each step
    [U(k), mode(k+1)] = hybrid_controller(X(:,k), mode(k), p, c);
    f  = @(x) pendubot_dynamics(x, U(k), p);
    k1 = f(X(:,k));  k2 = f(X(:,k) + h/2*k1);  k3 = f(X(:,k) + h/2*k2);  k4 = f(X(:,k) + h*k3);
    X(:,k+1) = X(:,k) + h/6*(k1 + 2*k2 + 2*k3 + k4);
end

ang  = atan2(sin(X(1:2,:)), cos(X(1:2,:)))*180/pi;    % wrapped to +-180 deg
last = find(max(abs(ang)) > 2, 1, 'last');            % 2 deg band is a test choice
fprintf('Mass data: %s\n', p.massSource);
if max(abs(ang(:,end))) < 0.1, r = 'PASS'; else, r = 'FAIL'; end
fprintf('%s  Final angle error = %.3g deg (limit 0.1)\n', r, max(abs(ang(:,end))));
fprintf('      Inside 2 deg from t = %.2f s, peak torque %.2f N*m, mode switches %d\n', ...
    t(last+1), max(abs(U)), sum(abs(diff(mode))));

fig = figure('Color', 'w');
subplot(3,1,1); plot(t, ang(1,:), '.', t, ang(2,:), '.', 'MarkerSize', 3); grid on;
ylabel('Angle [deg]'); legend('q1', 'q2'); title('Swing-up and balance from hanging');
subplot(3,1,2); plot(t(1:N), U, 'LineWidth', 1); grid on; ylabel('Torque [N m]');
subplot(3,1,3); plot(t, mode, 'LineWidth', 1.2); grid on; ylim([-0.1 1.1]);
ylabel('Mode'); xlabel('Time [s]');
print(fig, fullfile(fileparts(mfilename('fullpath')), '..', 'results', 'swingup_matlab.png'), '-dpng', '-r150');
