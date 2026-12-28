function r = run_case_real(kind, x0, T, d2, p, pt, c, useSwing, opt)
%RUN_CASE  One closed-loop run in plain MATLAB.
%   kind: 'lqr', 'pid', 'fuzzy' or 'nmpc'.  d2: joint 2 pulse [N*m], on from 1.0 to 1.1 s.
%   p: parameters the controller believes.  pt: the true plant (use p if the same).
%   useSwing: true allows swing-up, false allows balance only. In balance-only runs the
%   motor switches off for good once link 1 passes 90 deg, which counts as a fall.
%   r.tFall is that time, or NaN if the arm did not fall.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.


% Realistic simulation options (disabled by default).
if nargin < 9 || isempty(opt)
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


c.kind = kind;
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

% Approximate quantization error variance.
if opt.encoderBits > 0
    resolution = 2*pi / 2^opt.encoderBits;

    measurementVariance = measurementVariance ...
        + resolution^2 / 12;
end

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
        [tau, mode, mem] = hybrid_controller(x_meas, mode, p, c, mem);
        r.cpu(k) = toc(t0);
    else
        tau = 0;                               % motor off after a fall
    end
    % Record requested controller torque.
    r.tau_cmd(k) = tau;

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
    k1 = pendubot_dynamics(x, tau, pt, d);
    k2 = pendubot_dynamics(x + h/2*k1, tau, pt, d);
    k3 = pendubot_dynamics(x + h/2*k2, tau, pt, d);
    k4 = pendubot_dynamics(x + h*k3, tau, pt, d);
    r.x(:,k+1) = x + h/6*(k1 + 2*k2 + 2*k3 + k4);

    % Predict estimated state for the next time step.
    if strcmp(opt.estimator, 'ekf')
        [xh, P] = ekf_predict(xh, P, tau, p, qa);
    end
end
end
