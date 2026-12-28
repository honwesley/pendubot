% CHECK_SENSOR_NOISE
% Compare PID performance with and without sensor noise.
%
% q1: absolute angle from vertically UP.
% q2: relative angle to link 1.
% x = [q1; q2; q1dot; q2dot].

clear;
rng(42);

p = params();
c = controller_params(p);

kind = 'pid';
x0 = p.x0_balance;
T = 4;
d2 = 0;
useSwing = false;

% Perfect measurements
opt.noiseStd = 0;
r_clean = run_case_real(kind, x0, T, d2, ...
    p, p, c, useSwing, opt);

% Noisy measurements (assumed 0.1 degree standard deviation)
opt.noiseStd = deg2rad(0.1);
r_noisy = run_case_real(kind, x0, T, d2, ...
    p, p, c, useSwing, opt);

% Compare joint angles and motor torque
figure;

subplot(3,1,1);
plot(r_clean.t, rad2deg(r_clean.x(1,:)));
hold on;
plot(r_noisy.t, rad2deg(r_noisy.x(1,:)));
ylabel('q1 (deg)');
legend('Clean', 'Noisy');
grid on;

subplot(3,1,2);
plot(r_clean.t, rad2deg(r_clean.x(2,:)));
hold on;
plot(r_noisy.t, rad2deg(r_noisy.x(2,:)));
ylabel('q2 (deg)');
legend('Clean', 'Noisy');
grid on;

subplot(3,1,3);
plot(r_clean.t(1:end-1), r_clean.tau);
hold on;
plot(r_noisy.t(1:end-1), r_noisy.tau);
ylabel('Torque (Nm)');
xlabel('Time (s)');
legend('Clean', 'Noisy');
grid on;

sgtitle('PID: Effect of Encoder Noise');