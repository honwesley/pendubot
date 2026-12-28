function animate_pendubot(t, X, tau, p, name, events)
%ANIMATE_PENDUBOT  Play a run and save it as results/<name>.mp4.
%   animate_pendubot(t, X, tau, p, 'swingup')
%   t: times [s].  X: states, 4-by-N or N-by-4.  tau: torque [N*m].
%   events (optional): captions, one row each, {start time, end time, 'text'}.
%   Works on check_swingup output (t, X, U) and on Simulink logs.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

if nargin < 6, events = cell(0, 3); end
fps = 30;                                          % video frame rate, plays in real time
t = t(:);
if size(X,1) ~= numel(t), X = X.'; end             % now N-by-4
tau = tau(:);
tau(end+1:numel(t)) = tau(end);                    % one torque per step, so pad the last

% Joint positions: up is +y, positive angles lean toward +x
ex = p.l1*sin(X(:,1));       ey = p.l1*cos(X(:,1));                 % elbow
tx = ex + p.l2*sin(X(:,1)+X(:,2));  ty = ey + p.l2*cos(X(:,1)+X(:,2));   % tip
ang = atan2(sin(X(:,1:2)), cos(X(:,1:2)))*180/pi;                  % wrapped [deg]
L = 1.15*(p.l1 + p.l2);

fig = figure('Color', 'w', 'Position', [100 100 1100 600], 'Resize', 'off');

axes('Position', [0.04 0.12 0.48 0.80]); hold on; grid on;
axis equal; axis([-L L -L L]);
xlabel('x [m]'); ylabel('y [m]');
ttl   = title('');
trail = plot(tx(1), ty(1), '-', 'Color', [0.80 0.80 0.80], 'LineWidth', 1);
link1 = plot([0 ex(1)], [0 ey(1)], '-', 'Color', [0.00 0.45 0.74], 'LineWidth', 9);
link2 = plot([ex(1) tx(1)], [ey(1) ty(1)], '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 9);
plot(0, 0, 'ks', 'MarkerSize', 14, 'MarkerFaceColor', 'k');
elbow = plot(ex(1), ey(1), 'ko', 'MarkerSize', 7, 'MarkerFaceColor', 'w');

axes('Position', [0.60 0.57 0.37 0.35]); hold on; grid on;
plot(t, ang(:,1), '.', 'Color', [0.00 0.45 0.74], 'MarkerSize', 4);
plot(t, ang(:,2), '.', 'Color', [0.85 0.33 0.10], 'MarkerSize', 4);
cur1 = plot([0 0], [-180 180], 'k-');
axis([t(1) t(end) -180 180]); ylabel('Angle [deg]'); title('q1 (blue), q2 (orange)');

axes('Position', [0.60 0.10 0.37 0.35]); hold on; grid on;
plot(t, tau, '-', 'Color', [0.47 0.67 0.19]);
cur2 = plot([0 0], 1.1*p.tauMax*[-1 1], 'k-');
axis([t(1) t(end) 1.1*p.tauMax*[-1 1]]); ylabel('Torque [N m]'); xlabel('Time [s]');

axes('Position', [0 0 1 1], 'Visible', 'off'); axis([0 1 0 1]);
text(0.28, 0.02, sprintf('Simulation. Masses, friction and the %g N m limit are assumed.', p.tauMax), ...
    'HorizontalAlignment', 'center', 'FontSize', 10);

file = fullfile(fileparts(mfilename('fullpath')), '..', 'results', [name '.mp4']);
v = VideoWriter(file, 'MPEG-4');
v.FrameRate = fps;
open(v);
for tk = t(1):1/fps:t(end)
    if ~ishandle(fig), break; end                  % figure closed by the user
    k = find(t <= tk + 1e-9, 1, 'last');
    j = find(t >= tk - 0.5, 1);                    % tip trail: last 0.5 s
    set(trail, 'XData', tx(j:k), 'YData', ty(j:k));
    set(link1, 'XData', [0 ex(k)], 'YData', [0 ey(k)]);
    set(link2, 'XData', [ex(k) tx(k)], 'YData', [ey(k) ty(k)]);
    set(elbow, 'XData', ex(k), 'YData', ey(k));
    set([cur1 cur2], 'XData', [tk tk]);
    cap = '';
    for e = 1:size(events, 1)
        if tk >= events{e,1} && tk <= events{e,2}, cap = ['   ' events{e,3}]; end
    end
    set(ttl, 'String', [sprintf('Pendubot   t = %.2f s', tk) cap]);
    drawnow;
    writeVideo(v, getframe(fig));
end
close(v);
fprintf('Saved %s\n', file);
end
