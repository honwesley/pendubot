function simscape_video()
%SIMSCAPE_VIDEO  Section 11.1: video of the CAD arm swinging up, from the Simscape model.
% Runs a 6 s LQR swing-up in pendubot_simscape and saves results/simscape_swingup.mp4.
% It draws the CAD shapes in a normal figure, so it does not need the Mechanics Explorer or Java.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
simdir = fileparts(mfilename('fullpath'));
caddir = fullfile(simdir, '..', 'cad', 'step', 'simscape');
addpath(simdir, fullfile(simdir, '..', 'matlab'), caddir);
mdl = 'pendubot_simscape';

% --- Motion from Simscape ---
p = params();
v = {'p', p; 'c', controller_params(p); 'x0', p.x0_hang; 'motorOn', 1};
for i = 1:size(v, 1), assignin('base', v{i,1}, v{i,2}); end
load_system(fullfile(simdir, [mdl '.slx']));
set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'off');
out = sim(mdl, 'StopTime', '6');
t = out.x_log.Time(:);
x = squeeze(out.x_log.Data);  if size(x, 2) ~= 4, x = x.'; end

draw_cad_video(t, x, p, caddir, fullfile(simdir, '..', 'results', 'simscape_swingup.mp4'));
end

function draw_cad_video(t, x, p, caddir, file)
fig = figure('Color', 'w', 'Position', [80 80 1280 720], 'Resize', 'off');
ax  = axes('Position', [0 0 1 1]);  hold(ax, 'on');
axis(ax, 'equal');  axis(ax, [-680 680 -400 400 -830 660]);  axis(ax, 'off');
aim = [0 0 -85];  far = 9000;  az = 28*pi/180;  el = 12*pi/180;       % seen from the front, a little to the right and above [mm]
set(ax, 'Projection', 'perspective', 'Clipping', 'off', 'CameraTarget', aim, 'CameraUpVector', [0 0 1], ...
    'CameraPosition', aim + far*[sin(az)*cos(el), -cos(az)*cos(el), sin(el)], 'CameraViewAngle', 10);

% The CAD is in mm with the link along -y and the joint axis along z. Turn it upright.
base  = hgtransform('Parent', ax, 'Matrix', makehgtform('xrotate', -pi/2));
link1 = hgtransform('Parent', base);
link2 = hgtransform('Parent', link1);
body  = struct('stand', base, 'link1', link1, 'link2', link2);
T = readtable(fullfile(caddir, 'parts.csv'), 'TextType', 'char', 'Delimiter', ',');
for i = 1:height(T)
    s = stlread(fullfile(caddir, strrep(T.file{i}, '.step', '.stl')));
    patch('Faces', s.ConnectivityList, 'Vertices', s.Points, 'Parent', body.(T.body{i}), ...
        'FaceColor', [T.red(i) T.green(i) T.blue(i)], 'FaceAlpha', T.opacity(i), 'EdgeColor', 'none', ...
        'FaceLighting', 'flat', 'BackFaceLighting', 'reverselit', ...
        'AmbientStrength', 0.45, 'DiffuseStrength', 0.65, 'SpecularStrength', 0.15);
end
light('Parent', ax, 'Position', [ 800 -1500 1500], 'Style', 'infinite');
light('Parent', ax, 'Position', [-1500 -800 600],  'Style', 'infinite', 'Color', [0.35 0.35 0.4]);

lab = axes('Position', [0 0 1 1], 'Visible', 'off');  axis(lab, [0 1 0 1]);
text(0.03, 0.93, 'Pendubot swing-up, Simscape Multibody', 'Parent', lab, 'FontSize', 18, 'FontWeight', 'bold');
clock = text(0.03, 0.87, '', 'Parent', lab, 'FontSize', 16);
text(0.03, 0.04, sprintf('Simulation. Masses, friction and the %g N m limit are assumed.', p.tauMax), ...
    'Parent', lab, 'FontSize', 12);

w = VideoWriter(file, 'MPEG-4');  w.FrameRate = 30;  w.Quality = 95;  open(w);
for tk = 0:1/30:t(end)
    k = find(t <= tk + 1e-9, 1, 'last');
    set(link1, 'Matrix', makehgtform('zrotate', x(k,1)));
    set(link2, 'Matrix', makehgtform('translate', [0 -1000*p.l1 0], 'zrotate', x(k,2)));
    set(clock, 'String', sprintf('t = %.2f s', tk));
    drawnow;
    writeVideo(w, getframe(fig));
end
close(w);
fprintf('Saved %s\n', file);
end
