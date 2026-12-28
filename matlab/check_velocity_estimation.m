% CHECK_VELOCITY_ESTIMATION
% Compare ideal sensing and filtered velocity estimation.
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

% Experiment 1: Perfect sensing
opt.noiseStd = 0;
opt.estimator = 'none';

r_clean = run_case_real(kind, x0, T, d2, ...
    p, p, c, useSwing, opt);

% Experiment 2: Noisy angles, perfect velocities
rng(42);
opt.noiseStd = deg2rad(0.1);

r_noisy = run_case_real(kind, x0, T, d2, ...
    p, p, c, useSwing, opt);

% Experiment 3: Noisy angles, estimated velocities
rng(42);
opt.estimator = 'filtered';

r_filtered = run_case_real(kind, x0, T, d2, ...
    p, p, c, useSwing, opt);

% Compare controller performance
figure;

subplot(3,1,1);
plot(r_clean.t, rad2deg(r_clean.x(1,:)));
hold on;
plot(r_noisy.t, rad2deg(r_noisy.x(1,:)));
plot(r_filtered.t, rad2deg(r_filtered.x(1,:)));
ylabel('q1 (deg)');
legend('Clean','Noisy','Filtered');
grid on;

subplot(3,1,2);
plot(r_clean.t, rad2deg(r_clean.x(2,:)));
hold on;
plot(r_noisy.t, rad2deg(r_noisy.x(2,:)));
plot(r_filtered.t, rad2deg(r_filtered.x(2,:)));
ylabel('q2 (deg)');
legend('Clean','Noisy','Filtered');
grid on;

subplot(3,1,3);
plot(r_clean.t(1:end-1), r_clean.tau);
hold on;
plot(r_noisy.t(1:end-1), r_noisy.tau);
plot(r_filtered.t(1:end-1), r_filtered.tau);
ylabel('Torque (Nm)');
xlabel('Time (s)');
legend('Clean','Noisy','Filtered');
grid on;

sgtitle('PID: Effect of Velocity Estimation');

% Compare estimated and true velocities
figure;

for j = 1:2
    subplot(2,1,j);

    plot(r_filtered.t, r_filtered.x(j+2,:));
    hold on;
    plot(r_filtered.t(1:end-1), ...
        r_filtered.xhat(j+2,:));

    ylabel(sprintf('dq%d/dt (rad/s)', j));
    legend('True','Estimated');
    grid on;
end

xlabel('Time (s)');
sgtitle('True vs Estimated Angular Velocities');
