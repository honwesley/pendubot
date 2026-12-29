function r = run_case_real_rl(x0, T, d2, p, pt, c, useSwing, opt)
%RUN_CASE_REAL_RL  Copy of matlab/run_case_real.m that takes any controller.
%   c.controller: called every control step as [tau, mode, mem] = c.controller(x, mode, p, c, mem).
%   c.nMem: size of its memory.  The rest of the code is unchanged. section8_rl.m checks that LQR
%   gives exactly the same run in both files.
%   d2: joint 2 pulse [N*m], on from 1.0 to 1.1 s.
%   p: parameters the controller believes.  pt: the true plant (use p if the same).
%   useSwing: true allows swing-up, false allows balance only. In balance-only runs the
%   motor switches off for good once link 1 passes 90 deg, which counts as a fall.
%   r.tFall is that time, or NaN if the arm did not fall.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Delay and friction (section 8.3). The controller is not told about either one.
%   opt.delaySteps: the torque reaches the motor this many control steps late (1 step = p.Ts).
%   opt.coulombFriction: [shoulder; elbow] Coulomb friction Fc [N*m], or one value for both.
%   It acts as -Fc*tanh(qd/0.01), which is smooth at zero speed, so it slows the arm but
%   cannot hold it perfectly still.
%   The EKF predicts with the torque that was really applied, as if read from motor current.

% Realistic simulation options (disabled by default).
if nargin < 8 || isempty(opt)
    opt = struct();
end

defaults = struct( ...
    'noiseStd', 0, ...
    'encoderBits', 0, ...
    'encoderCounts', 0, ...
    'delaySteps', 0, ...
    'coulombFriction', [0; 0], ...
    'estimator', 'none', ...
    'motorEnabled', false, ...
    'motorCurrentLimit', Inf, ...
    'motorKe', 0.210);

fields = fieldnames(defaults);

for i = 1:numel(fields)
    name = fields{i};
    if ~isfield(opt, name)
        opt.(name) = defaults.(name);
    end
end


Fc = opt.coulombFriction(:).*[1; 1];
nDelay = opt.delaySteps;
assert(nDelay >= 0 && nDelay == round(nDelay), 'opt.delaySteps must be a whole number, 0 or more.');
assert(all(Fc >= 0), 'opt.coulombFriction must be 0 or more.');

mode = 0;  mem = zeros(c.nMem, 1);
if ~useSwing, mode = 1;  c.Vlose = Inf; end
h = p.Ts;  N = round(T/h);
r.t = (0:N)*h;  r.x = zeros(4, N+1);  r.x(:,1) = x0;
r.tau = zeros(1, N);  r.mode = zeros(1, N);  r.cpu = zeros(1, N);  r.tFall = NaN;
% Filtered finite-difference velocity estimator.
fc = 30;                    % Assumed cutoff frequency (Hz)
alpha = exp(-2*pi*fc*h);

y_prev = [];
qd_hat = zeros(2,1);

% EKF initialization.
xh = zeros(4,1);

% Calculate encoder angular resolution.
resolution = 0;

if opt.encoderCounts > 0
    resolution = 2*pi / opt.encoderCounts;
elseif opt.encoderBits > 0
    resolution = 2*pi / 2^opt.encoderBits;
end

% Measurement uncertainty.
sigma = max(opt.noiseStd, 1e-4);

measurementVariance = sigma^2 + resolution^2/12;

R = measurementVariance * eye(2);

% Initial state uncertainty.
P = diag([R(1,1), R(2,2), 4, 4]);

% Assumed acceleration uncertainty (rad/s^2).
qa = 10;

% Store measurements and estimated states.
r.y = zeros(2,N);
r.xhat = zeros(4,N);

% Initialize motor electrical model.
m = motor_params();
m.Imax = opt.motorCurrentLimit;
m.ke = opt.motorKe;
motorCurrent = 0;

% Store motor data.
r.tau_cmd = zeros(1,N);
r.current = zeros(1,N);
r.voltage = zeros(1,N);

% Friction changes quickly near zero speed, so strong friction needs smaller plant steps.
nSub = max(1, ceil(h*friction_rate(Fc, pt)));
hs = h/nSub;

for k = 1:N
    x  = r.x(:,k);

    % Simulate noisy encoder measurements.
    y = x(1:2);

    if opt.noiseStd > 0
        y = y + opt.noiseStd * randn(2,1);
    end

    % Simulate encoder quantization.
    if resolution > 0
        y = round(y / resolution) * resolution;
    end

    switch opt.estimator
        case 'none'
            % Ideal velocities for baseline comparison.
            x_meas = [y; x(3:4)];

        case 'filtered'
            if k == 1
                qd_hat = zeros(2,1);
            else
                dy = y - y_prev;

                % Wrap angle differences to [-pi, pi].
                dy = atan2(sin(dy), cos(dy));

                % Finite-difference velocity.
                qd_raw = dy / h;

                % Low-pass filter.
                qd_hat = alpha * qd_hat ...
                    + (1-alpha) * qd_raw;
            end

            x_meas = [y; qd_hat];
        case 'ekf'
            if k == 1
                % Initialize using encoder measurements only.
                xh = [y; zeros(2,1)];
            else
                % Correct predicted state using measurements.
                [xh, P] = ekf_update(xh, P, y, R);
            end

            x_meas = xh;
        otherwise
            error('Unknown estimator: %s', opt.estimator);
    end

    y_prev = y;

    % Log measurements and estimated states.
    r.y(:,k) = y;
    r.xhat(:,k) = x_meas;

    if ~useSwing && isnan(r.tFall) && cos(x(1)) < 0, r.tFall = r.t(k); end   % fell
    if isnan(r.tFall)
        t0 = tic;
        [tau, mode, mem] = c.controller(x_meas, mode, p, c, mem);
        r.cpu(k) = toc(t0);
    else
        tau = 0;                               % motor off after a fall
    end
    % Record requested controller torque.
    r.tau_cmd(k) = tau;

    % Torque delay: use the request from nDelay steps ago. The cut after a fall is immediate.
    if nDelay > 0 && isnan(r.tFall)
        if k > nDelay, tau = r.tau_cmd(k-nDelay); else, tau = 0; end
    end

    % Simulate motor electrical dynamics.
    if opt.motorEnabled
        if isnan(r.tFall)
            [motorCurrent, tau, V] = motor_step( ...
                motorCurrent, tau, x(3), h, m);
        else
            % Idealized motor disconnection after a fall.
            motorCurrent = 0;
            tau = 0;
            V = 0;
        end

        r.current(k) = motorCurrent;
        r.voltage(k) = V;
    end

    % Record actual applied torque.
    r.tau(k) = tau;
    r.mode(k) = mode;
    on = r.t(k) > 1.0 - h/2 && r.t(k) < 1.1 - h/2;
    d  = [0; d2*on];
    for j = 1:nSub
        k1 = plant(x, tau, pt, d, Fc);
        k2 = plant(x + hs/2*k1, tau, pt, d, Fc);
        k3 = plant(x + hs/2*k2, tau, pt, d, Fc);
        k4 = plant(x + hs*k3, tau, pt, d, Fc);
        x  = x + hs/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    r.x(:,k+1) = x;

    % Predict estimated state for the next time step.
    if strcmp(opt.estimator, 'ekf')
        [xh, P] = ekf_predict(xh, P, tau, p, qa);
    end
end
end

function xd = plant(x, tau, pt, d, Fc)
% True arm: the project equations plus Coulomb friction at both joints.
xd = pendubot_dynamics(x, tau, pt, d - Fc.*tanh(x(3:4)/0.01));
end

function rate = friction_rate(Fc, pt)
% Fastest rate [1/s] at which friction can slow the joints near zero speed, over all elbow angles.
rate = 0;
for q2 = linspace(0, pi, 19)
    M = [pt.a + pt.d + 2*pt.h*cos(q2), pt.d + pt.h*cos(q2); pt.d + pt.h*cos(q2), pt.d];
    rate = max(rate, max(real(eig(M\diag(Fc/0.01)))));
end
end
