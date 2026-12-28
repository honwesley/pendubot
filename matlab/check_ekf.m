% CHECK_EKF
% Compare filtered finite differences and EKF.
%
% q1: absolute angle from vertically UP.
% q2: relative angle to link 1.
% x = [q1; q2; q1dot; q2dot].

clear;
p = params();
c = controller_params(p);

kind = 'pid';
x0 = p.x0_balance;
T = 4;
d2 = 0;
useSwing = false;

opt.noiseStd = deg2rad(0.1);

% Filtered finite-difference estimator.
rng(42);
opt.estimator = 'filtered';

r_filtered = run_case_real(kind, x0, T, d2, ...
    p, p, c, useSwing, opt);

% Extended Kalman Filter.
rng(42);
opt.estimator = 'ekf';

r_ekf = run_case_real(kind, x0, T, d2, ...
    p, p, c, useSwing, opt);

% Compare joint angles and motor torque.
figure;

for j = 1:2
    subplot(3,1,j);
    plot(r_filtered.t, rad2deg(r_filtered.x(j,:)));
    hold on;
    plot(r_ekf.t, rad2deg(r_ekf.x(j,:)));
    ylabel(sprintf('q%d (deg)',j));
    legend('Filtered','EKF');
    grid on;
end

subplot(3,1,3);
plot(r_filtered.t(1:end-1), r_filtered.tau);
hold on;
plot(r_ekf.t(1:end-1), r_ekf.tau);
ylabel('Torque (Nm)');
xlabel('Time (s)');
legend('Filtered','EKF');
grid on;

sgtitle('PID: Filtered vs EKF');

% Compare true and estimated velocities.
figure;

for j = 1:2
    subplot(2,2,2*j-1);
    plot(r_filtered.t, r_filtered.x(j+2,:));
    hold on;
    plot(r_filtered.t(1:end-1), ...
        r_filtered.xhat(j+2,:));
    title(sprintf('Filtered: Joint %d',j));
    ylabel('Velocity (rad/s)');
    xlabel('Time (s)');
    legend('True','Estimated');
    grid on;

    subplot(2,2,2*j);
    plot(r_ekf.t, r_ekf.x(j+2,:));
    hold on;
    plot(r_ekf.t(1:end-1), r_ekf.xhat(j+2,:));
    title(sprintf('EKF: Joint %d',j));
    ylabel('Velocity (rad/s)');
    xlabel('Time (s)');
    legend('True','Estimated');
    grid on;
end

sgtitle('Velocity Estimation Comparison');

% Calculate performance metrics.
runs = {r_filtered, r_ekf};
names = {'Filtered', 'EKF'};

for i = 1:2
    r = runs{i};

    torqueRMS = sqrt(mean(r.tau.^2));
    saturation = 100*mean(abs(r.tau) >= 3-1e-6);

    error = r.x(3:4,1:end-1) - r.xhat(3:4,:);
    velocityRMSE = sqrt(mean(error.^2,2));

    fprintf('\n%s:\n',names{i});
    fprintf('RMS torque: %.4f Nm\n',torqueRMS);
    fprintf('Saturation: %.2f%%\n',saturation);
    fprintf('Joint 1 velocity RMSE: %.4f rad/s\n', ...
        velocityRMSE(1));
    fprintf('Joint 2 velocity RMSE: %.4f rad/s\n', ...
        velocityRMSE(2));
    fprintf('Fell: %d\n',~isnan(r.tFall));
end