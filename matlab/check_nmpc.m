%CHECK_NMPC  Section 5.3: NMPC against LQR.
% Run from the matlab folder. Saves one PNG in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Start angles, pulse size, run lengths and the 2 deg band are test choices.

p = params();  c = controller_params(p);
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
fprintf('Mass data: %s\nThis takes a few minutes.\n\n', p.massSource);

% --- 1. The fast prediction model matches pendubot_dynamics ---
z = [0.3; -0.4; 1; -2];  v = 0.2*ones(c.nmpc.blocks, 1);
r = nmpc_predict(z, v, p, c);
x = z;  h = c.nmpc.h;
for k = 1:round(c.nmpc.horizon/h)
    e = [atan2(sin(x(1:2)), cos(x(1:2))); x(3:4)];
    u = max(-p.tauMax, min(p.tauMax, max(-p.tauMax, min(p.tauMax, -c.K*e)) + 0.2));
    k1 = pendubot_dynamics(x, u, p);           k2 = pendubot_dynamics(x + h/2*k1, u, p);
    k3 = pendubot_dynamics(x + h/2*k2, u, p);  k4 = pendubot_dynamics(x + h*k3, u, p);
    x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
e = [atan2(sin(x(1:2)), cos(x(1:2))); x(3:4)];
d = max(abs(c.cholP\r(end-3:end) - e));
if d < 1e-6, s = 'PASS'; else, s = 'FAIL'; end
fprintf('%s  Prediction model vs pendubot_dynamics = %.3g (limit 1e-06)\n\n', s, d);

% --- 2. Same three tests as the other controllers ---
tests = {'5 deg start', 'Pulse', 'Swing-up'};
x0s = {p.x0_balance, p.x0_upright, p.x0_hang};  T = [3 3 6];  d2s = [0 0.05 0];
cpu = [];
for j = 1:3
    r = run_case('nmpc', x0s{j}, T(j), d2s(j), p, p, c, j == 3);
    m = run_metrics(r, 1.1*(d2s(j) ~= 0));
    if isnan(m.recovery), s = 'FAIL'; else, s = 'PASS'; end
    fprintf('%s  %-11s settles in %.2f s, peak %.2f / %.2f deg, torque peak %.2f, RMS %.3f N*m\n', ...
        s, tests{j}, m.recovery, m.peak1, m.peak2, m.tauPeak, m.tauRms);
    if j < 3, cpu = [cpu, r.cpu(1:round(c.nmpc.Ts/p.Ts):end)]; end %#ok<AGROW>
end

% --- 3. Larger starts, where the torque limit matters ---
angles = [20 25 28 30 32 36];  R = cell(1, 2);
fprintf('\n%-16s %10s %10s\n', 'Start on link 1', 'LQR', 'NMPC');
for a = angles
    kinds = {'lqr', 'nmpc'};  t = [0 0];
    for i = 1:2
        r = run_case(kinds{i}, [a*pi/180; 0; 0; 0], 2.5, 0, p, p, c, false);
        m = run_metrics(r, 0);  t(i) = m.settle;
        if a == 30, R{i} = r; end
    end
    fprintf('%6d deg       %8.2f s %8.2f s\n', a, t);
end
fprintf('NaN means it did not settle in 2.5 s.\n');

% --- 4. Time per solve on this computer ---
fprintf('\nSolve time: median %.1f ms, worst %.1f ms. A new plan is due every %.0f ms.\n', ...
    1e3*median(cpu), 1e3*max(cpu), 1e3*c.nmpc.Ts);

% Traces stop when the arm falls (link 1 past 90 deg), because the motor is off after that.
fig = figure('Color', 'w');
for i = 1:2
    ang = R{i}.x(1:2,:)*180/pi;  n = numel(R{i}.t);  name = [upper(kinds{i}) ' from 30 deg: balances'];
    if ~isnan(R{i}.tFall)
        n = find(R{i}.t >= R{i}.tFall, 1);  name = [upper(kinds{i}) ' from 30 deg: falls'];
    end
    subplot(2,2,i); plot(R{i}.t(1:n), ang(:,1:n), 'LineWidth', 1.2); grid on; hold on;
    axis([0 1.5 -120 120]); ylabel('Angle [deg]'); title(name);
    if ~isnan(R{i}.tFall)
        plot(R{i}.t(n), ang(1,n), 'rx', 'MarkerSize', 10, 'LineWidth', 2);
        text(R{i}.t(n) + 0.06, ang(1,n), sprintf('Fell at %.2f s, motor off', R{i}.tFall));
    end
    legend('q1', 'q2', 'Location', 'southeast');
    n = min(n, numel(R{i}.tau));
    subplot(2,2,i+2); plot(R{i}.t(1:n), R{i}.tau(1:n), 'LineWidth', 1.2); grid on;
    axis([0 1.5 -3.3 3.3]); ylabel('Torque [N m]'); xlabel('Time [s]');
end
print(fig, fullfile(outdir, 'nmpc_vs_lqr.png'), '-dpng', '-r150');
