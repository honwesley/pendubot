%CHECK_RANDOM_STARTS  Swing-up reliability from many random starts near hanging.
% Run from the matlab folder. Saves ../results/random_starts.png.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Start ranges, run length and the 2 deg band are test choices.

nRuns = 20;  T = 10;
p = params();  c = controller_params(p);
h = p.Ts;  N = round(T/h);
rng(1);                                            % same starts every time
settle = zeros(1, nRuns);  switches = zeros(1, nRuns);

for i = 1:nRuns
    x = [pi + 0.6*(rand-0.5); 0.6*(rand-0.5); 2*rand-1; 2*rand-1];
    mode = 0;  last = 0;
    for k = 1:N
        [tau, new] = hybrid_controller(x, mode, p, c);
        switches(i) = switches(i) + (new ~= mode);  mode = new;
        k1 = pendubot_dynamics(x, tau, p);
        k2 = pendubot_dynamics(x + h/2*k1, tau, p);
        k3 = pendubot_dynamics(x + h/2*k2, tau, p);
        k4 = pendubot_dynamics(x + h*k3, tau, p);
        x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
        if max(abs(atan2(sin(x(1:2)), cos(x(1:2))))) > 2*pi/180, last = k; end
    end
    settle(i) = last*h;
    if settle(i) > T - 0.5, settle(i) = NaN; end   % NaN: did not settle in time
    fprintf('Run %2d of %d: inside 2 deg from %5.2f s, switches %d\n', i, nRuns, settle(i), switches(i));
end

good = ~isnan(settle);
fprintf('\nMass data: %s\n', p.massSource);
if all(good), r = 'PASS'; else, r = 'FAIL'; end
fprintf('%s  Balanced in %d of %d runs\n', r, sum(good), nRuns);
fprintf('      Median time %.2f s, slowest %.2f s, average switches %.1f\n', ...
    median(settle(good)), max(settle(good)), mean(switches));

fig = figure('Color', 'w');
subplot(2,1,1); bar(settle); grid on; ylabel('Time to 2 deg [s]');
title('Swing-up from random starts near hanging');
subplot(2,1,2); bar(switches); grid on; ylabel('Mode switches'); xlabel('Run');
print(fig, fullfile(fileparts(mfilename('fullpath')), '..', 'results', 'random_starts.png'), '-dpng', '-r150');
