function animate_compare(runs, names, p, name, speed, events)
%ANIMATE_COMPARE  Play several runs side by side and save results/<name>.mp4.
%   runs: cell array of run_case results of the same length.  names: one label each.
%   speed: 1 is real time, 0.5 is half speed.
%   events: captions, one row each, {start time, end time, 'text'}. Use cell(0,3) for none.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

fps = 30;
n = numel(runs);  t = runs{1}.t;  L = 1.15*(p.l1 + p.l2);
fig = figure('Color', 'w', 'Position', [100 100 1280 640], 'Resize', 'off');
w = 1/n;
for i = 1:n
    X = runs{i}.x;
    ex{i} = p.l1*sin(X(1,:));                 ey{i} = p.l1*cos(X(1,:)); %#ok<AGROW>
    tx{i} = ex{i} + p.l2*sin(X(1,:)+X(2,:));  ty{i} = ey{i} + p.l2*cos(X(1,:)+X(2,:)); %#ok<AGROW>
    ang{i} = max(abs(atan2(sin(X(1:2,:)), cos(X(1:2,:)))))*180/pi; %#ok<AGROW>  % worst angle

    axes('Position', [(i-1)*w+0.01, 0.40, w-0.02, 0.44]); hold on;
    axis equal; axis([-L L -L L]); set(gca, 'XTick', [], 'YTick', []); box on;
    ttl(i) = title(names{i}, 'FontSize', 15); %#ok<AGROW>
    trail(i) = plot(tx{i}(1), ty{i}(1), '-', 'Color', [0.8 0.8 0.8]); %#ok<AGROW>
    link1(i) = plot([0 ex{i}(1)], [0 ey{i}(1)], '-', 'Color', [0.00 0.45 0.74], 'LineWidth', 7); %#ok<AGROW>
    link2(i) = plot([ex{i}(1) tx{i}(1)], [ey{i}(1) ty{i}(1)], '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 7); %#ok<AGROW>
    plot(0, 0, 'ks', 'MarkerSize', 10, 'MarkerFaceColor', 'k');

    axes('Position', [(i-1)*w+0.045, 0.14, w-0.06, 0.18]); hold on; grid on;
    plot(t(1:end-1), runs{i}.tau, '-', 'Color', [0.47 0.67 0.19]);
    cur(i) = plot([0 0], 1.1*p.tauMax*[-1 1], 'k-'); %#ok<AGROW>
    axis([0 t(end) 1.1*p.tauMax*[-1 1]]); xlabel('Time [s]');
    if i == 1, ylabel('Torque [N m]'); end
end
axes('Position', [0 0 1 1], 'Visible', 'off'); axis([0 1 0 1]); hold on;
head = text(0.5, 0.95, '', 'HorizontalAlignment', 'center', 'FontSize', 15);
text(0.5, 0.03, sprintf('Simulation. Masses, friction and the %g N m limit are assumed.', p.tauMax), ...
    'HorizontalAlignment', 'center', 'FontSize', 11);

file = fullfile(fileparts(mfilename('fullpath')), '..', 'results', [name '.mp4']);
v = VideoWriter(file, 'MPEG-4');  v.FrameRate = fps;
open(v);
for tk = 0:speed/fps:t(end)
    if ~ishandle(fig), break; end                  % figure closed by the user
    k = find(t <= tk + 1e-9, 1, 'last');  j = find(t >= tk - 0.5, 1);
    for i = 1:n
        set(trail(i), 'XData', tx{i}(j:k), 'YData', ty{i}(j:k));
        set(link1(i), 'XData', [0 ex{i}(k)], 'YData', [0 ey{i}(k)]);
        set(link2(i), 'XData', [ex{i}(k) tx{i}(k)], 'YData', [ey{i}(k) ty{i}(k)]);
        set(cur(i), 'XData', [tk tk]);
        s = names{i};
        if t(k) >= runs{i}.tFall, s = [s ': fell, motor off']; %#ok<AGROW>
        elseif ang{i}(k) < 2, s = [s ': within 2 deg']; end %#ok<AGROW>
        set(ttl(i), 'String', s);
    end
    cap = sprintf('t = %.2f s', tk);
    if speed ~= 1, cap = sprintf('%s   (%g x speed)', cap, speed); end
    for e = 1:size(events, 1)
        if tk >= events{e,1} && tk <= events{e,2}, cap = [cap '   ' events{e,3}]; end %#ok<AGROW>
    end
    set(head, 'String', cap);
    drawnow;
    writeVideo(v, getframe(fig));
end
close(v);
fprintf('Saved %s\n', file);
end
