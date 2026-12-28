function app = pendubot_app()
%PENDUBOT_APP  Section 12.2: try the four controllers with sliders.
% Run from the matlab folder, change the settings, then press Run.
% The simulation is run_case, the same function the check scripts use.
% app holds the controls so that check_app can use them. The last run is in app.fig.UserData.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Slider ranges and the 2 deg band are choices. Masses, friction and the torque limit are assumed.

p0 = params();
blue = [0.00 0.45 0.74];  orange = [0.85 0.33 0.10];  green = [0.47 0.67 0.19];
r = [];                                    % last run
playing = 0;                               % goes up to stop an older animation

% --- Window ---
fig = uifigure('Name', 'Pendubot', 'Position', [80 80 1180 680]);
if ~isMATLABReleaseOlderThan('R2025a'), theme(fig, 'light'); end
main = uigridlayout(fig, [1 2]);
main.ColumnWidth = {340, '1x'};
left = uigridlayout(main, [17 2]);
left.ColumnWidth = {'1x', 70};
left.RowHeight = [{22, 26, 24}, repmat({20, 42}, 1, 5), {22, 26, 34, '1x'}];
left.RowSpacing = 5;

% --- Settings ---
place(uilabel(left, 'Text', 'Controller', 'FontWeight', 'bold'), 1, [1 2]);
ui.kind = uidropdown(left, 'Items', {'LQR', 'PID', 'Fuzzy', 'NMPC'}, ...
    'ItemsData', {'lqr', 'pid', 'fuzzy', 'nmpc'}, 'Value', 'lqr');
place(ui.kind, 2, [1 2]);
ui.swing = uicheckbox(left, 'Text', 'Swing up first (off = balance only)', 'Value', true);
place(ui.swing, 3, [1 2]);
ui.angle = setting(4,  'Link 1 start [deg], 0 = up, 180 = hanging', [-180 180], 180, -180:90:180);
ui.push  = setting(6,  'Push on joint 2 at 1.0 s, for 0.1 s [N m]', [-0.2 0.2], 0, -0.2:0.1:0.2);
ui.mass  = setting(8,  'Extra tip mass, unknown to controller [kg]', [0 0.4], 0, 0:0.1:0.4);
ui.limit = setting(10, 'Motor torque limit [N m]', [0.5 6], p0.tauMax, 1:6);
ui.time  = setting(12, 'Run length [s]', [2 20], 8, [2 5 10 15 20]);
place(uilabel(left, 'Text', 'Playback', 'FontWeight', 'bold'), 14, [1 2]);
ui.speed = uidropdown(left, 'Items', {'Real time', 'Half speed', 'Quarter speed', 'Off, show the end'}, ...
    'ItemsData', [1 0.5 0.25 0], 'Value', 1);
place(ui.speed, 15, [1 2]);
buttons = uigridlayout(left, [1 2]);
buttons.Padding = [0 0 0 0];
place(buttons, 16, [1 2]);
ui.run    = uibutton(buttons, 'Text', 'Run', 'FontWeight', 'bold', 'ButtonPushedFcn', @on_run);
ui.replay = uibutton(buttons, 'Text', 'Replay', 'Enable', 'off', 'ButtonPushedFcn', @on_replay);
ui.status = uilabel(left, 'Text', 'Press Run to start.', 'WordWrap', 'on', 'VerticalAlignment', 'top');
place(ui.status, 17, [1 2]);

% --- Arm and plots ---
right = uigridlayout(main, [3 2]);
right.RowHeight = {'1x', '1x', 20};
right.ColumnWidth = {'1.25x', '1x'};
L = 1.15*(p0.l1 + p0.l2);
armAx = uiaxes(right);  place(armAx, [1 2], 1);
hold(armAx, 'on');  grid(armAx, 'on');
axis(armAx, 'equal');  axis(armAx, [-L L -L L]);
xlabel(armAx, 'x [m]');  ylabel(armAx, 'y [m]');
trail = plot(armAx, 0, 0, '-', 'Color', [0.80 0.80 0.80]);
link1 = plot(armAx, [0 0], [0 0], '-', 'Color', blue,   'LineWidth', 9);
link2 = plot(armAx, [0 0], [0 0], '-', 'Color', orange, 'LineWidth', 9);
plot(armAx, 0, 0, 'ks', 'MarkerSize', 14, 'MarkerFaceColor', 'k');
elbow = plot(armAx, 0, 0, 'ko', 'MarkerSize', 7, 'MarkerFaceColor', 'w');

angAx = uiaxes(right);  place(angAx, 1, 2);
hold(angAx, 'on');  grid(angAx, 'on');
q1Line = plot(angAx, 0, 0, '.', 'Color', blue,   'MarkerSize', 4);
q2Line = plot(angAx, 0, 0, '.', 'Color', orange, 'MarkerSize', 4);
angCur = plot(angAx, [0 0], [-180 180], 'k-');
ylabel(angAx, 'Angle [deg]');  title(angAx, 'q1 (blue), q2 (orange)');

tauAx = uiaxes(right);  place(tauAx, 2, 2);
hold(tauAx, 'on');  grid(tauAx, 'on');
tauLine = plot(tauAx, 0, 0, '-', 'Color', green);
tauCur  = plot(tauAx, [0 0], [-1 1], 'k-');
ylabel(tauAx, 'Torque [N m]');  xlabel(tauAx, 'Time [s]');

place(uilabel(right, 'Text', 'Simulation. Masses, friction and the torque limit are assumed, not measured.'), 3, [1 2]);

ui.fig = fig;
show_start();
if nargout > 0, app = ui; end

    function field = setting(row, name, limits, value, ticks)
        % Label, slider and number box that follow each other
        place(uilabel(left, 'Text', name), row, [1 2]);
        slider = uislider(left, 'Limits', limits, 'Value', value, 'MajorTicks', ticks);
        place(slider, row+1, 1);
        field = uieditfield(left, 'numeric', 'Limits', limits, 'Value', value, 'ValueDisplayFormat', '%.4g');
        place(field, row+1, 2);
        slider.ValueChangingFcn = @(~, e) follow(field, e.Value);
        slider.ValueChangedFcn  = @(s, ~) follow(field, s.Value);
        field.ValueChangedFcn   = @(f, ~) follow(slider, f.Value);
    end

    function follow(other, value)
        other.Value = value;
        show_start();
    end

    function show_start()
        % Arm at the chosen start angle. Also stops an animation that is running.
        playing = playing + 1;
        set(trail, 'XData', NaN, 'YData', NaN);
        draw_arm(ui.angle.Value*pi/180, 0);
        title(armAx, 'Start position');
    end

    function on_run(~, ~)
        playing = playing + 1;
        ui.run.Enable = 'off';  ui.replay.Enable = 'off';
        ui.status.Text = 'Simulating...';
        drawnow;
        try
            simulate();
        catch err
            ui.run.Enable = 'on';
            ui.status.Text = ['Error: ' err.message];
            rethrow(err);
        end
        ui.run.Enable = 'on';  ui.replay.Enable = 'on';
        play();
    end

    function on_replay(~, ~)
        play();
    end

    function simulate()
        p = p0;  p.tauMax = ui.limit.Value;           % the controller knows the limit
        pt = add_tip_mass(p, ui.mass.Value);          % but not the extra mass
        T = ui.time.Value;
        x0 = [ui.angle.Value*pi/180; 0; 0; 0];
        r = run_case(ui.kind.Value, x0, T, ui.push.Value, p, pt, controller_params(p), ui.swing.Value);
        m = run_metrics(r, 0);
        fig.UserData = struct('r', r, 'm', m);

        ang = atan2(sin(r.x(1:2,:)), cos(r.x(1:2,:)))*180/pi;
        set(q1Line, 'XData', r.t, 'YData', ang(1,:));
        set(q2Line, 'XData', r.t, 'YData', ang(2,:));
        set(tauLine, 'XData', r.t(1:end-1), 'YData', r.tau);
        axis(angAx, [0 r.t(end) -180 180]);
        axis(tauAx, [0 r.t(end) 1.1*p.tauMax*[-1 1]]);
        set(tauCur, 'YData', 1.1*p.tauMax*[-1 1]);

        name = ui.kind.Items{strcmp(ui.kind.ItemsData, ui.kind.Value)};
        if ~isnan(r.tFall)
            txt = sprintf('%s: fell at %.2f s (link 1 past 90 deg, motor off).', name, r.tFall);
        elseif ~(m.settle <= T - 0.5)                  % must hold for the last 0.5 s
            txt = sprintf('%s: not balanced after %g s.', name, T);
        elseif m.settle == 0
            txt = sprintf('%s: stayed within 2 deg the whole time.', name);
        else
            txt = sprintf('%s: balanced. Stays within 2 deg from %.2f s.', name, m.settle);
        end
        ui.status.Text = sprintf('%s\nPeak torque %.2f N m, RMS %.2f N m.', txt, m.tauPeak, m.tauRms);
    end

    function play()
        playing = playing + 1;  mine = playing;
        speed = ui.speed.Value;  n = numel(r.t);
        if speed == 0, show_frame(n); return; end
        clock = tic;  k = 0;
        while k < n
            k = min(n, 1 + floor(toc(clock)*speed/p0.Ts));
            show_frame(k);
            pause(0.02);                               % draws, and lets the buttons work
            if ~isvalid(fig) || playing ~= mine, return; end
        end
    end

    function show_frame(k)
        j = max(1, k - round(0.5/p0.Ts)):k;            % tip trail: last 0.5 s
        q1 = r.x(1,j);  q12 = q1 + r.x(2,j);
        set(trail, 'XData', p0.l1*sin(q1) + p0.l2*sin(q12), 'YData', p0.l1*cos(q1) + p0.l2*cos(q12));
        draw_arm(r.x(1,k), r.x(2,k));
        set([angCur tauCur], 'XData', r.t(k)*[1 1]);
        title(armAx, sprintf('t = %.2f s', r.t(k)));
    end

    function draw_arm(q1, q2)
        ex = p0.l1*sin(q1);            ey = p0.l1*cos(q1);             % elbow
        tx = ex + p0.l2*sin(q1 + q2);  ty = ey + p0.l2*cos(q1 + q2);   % tip
        set(link1, 'XData', [0 ex],  'YData', [0 ey]);
        set(link2, 'XData', [ex tx], 'YData', [ey ty]);
        set(elbow, 'XData', ex, 'YData', ey);
    end
end

function place(item, row, column)
item.Layout.Row = row;
item.Layout.Column = column;
end
