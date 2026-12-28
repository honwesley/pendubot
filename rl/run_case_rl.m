function r = run_case_rl(net, x0, T, d2, p, useSwing)
%RUN_CASE_RL  Same as matlab/run_case.m, with the network instead of the other controllers.
%   The torque is updated every 10 ms, as in training. d2: joint 2 pulse from 1.0 to 1.1 s.
%   useSwing = false: the motor switches off for good once link 1 passes 90 deg.
h = p.Ts;  N = round(T/h);  hold = round(0.01/h);
r.t = (0:N)*h;  r.x = zeros(4, N+1);  r.x(:,1) = x0;
r.tau = zeros(1, N);  r.cpu = zeros(1, N);  r.tFall = NaN;  command = 0;
for k = 1:N
    x = r.x(:,k);
    if ~useSwing && isnan(r.tFall) && cos(x(1)) < 0, r.tFall = r.t(k); end   % fell
    if mod(k - 1, hold) == 0
        t0 = tic;
        command = max(-p.tauMax, min(p.tauMax, rl_torque(x, net)));
        r.cpu(k) = toc(t0);
    end
    tau = command*isnan(r.tFall);              % motor off after a fall
    r.tau(k) = tau;
    on = r.t(k) > 1.0 - h/2 && r.t(k) < 1.1 - h/2;
    d  = [0; d2*on];
    k1 = pendubot_dynamics(x, tau, p, d);
    k2 = pendubot_dynamics(x + h/2*k1, tau, p, d);
    k3 = pendubot_dynamics(x + h/2*k2, tau, p, d);
    k4 = pendubot_dynamics(x + h*k3, tau, p, d);
    r.x(:,k+1) = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
end
