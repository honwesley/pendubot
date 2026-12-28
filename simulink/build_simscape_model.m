function build_simscape_model()
%BUILD_SIMSCAPE_MODEL  Section 11.1: build pendubot_simscape.slx from the CAD shapes.
% Replaces the file if it exists. Needs Simscape Multibody and cad/step/simscape.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% The CAD files are for looks only. Mass, center of mass and inertia come from p, so this
% is the same arm as pendubot_dynamics.m, but Simscape works out the motion by itself.
% The model reads p, c, x0 and motorOn (1 or 0) from the workspace. test_simscape sets them.

simdir = fileparts(mfilename('fullpath'));
caddir = fullfile(simdir, '..', 'cad', 'step', 'simscape');
addpath(simdir, fullfile(simdir, '..', 'matlab'), caddir);
mdl  = 'pendubot_simscape';
file = fullfile(simdir, [mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl, 0); end
evalin('base', sprintf('run(''%s'')', fullfile(simdir, 'init_pendubot.m')));   % p, c, x0
assignin('base', 'motorOn', 1);
load_system('simulink');  load_system('nesl_utility');  load_system('sm_lib');
new_system(mdl);

% --- World, gravity and solver ---
world = add('sm_lib/Frames and Transforms/World Frame', 'World', [40 100 80 140]);
mech  = add('sm_lib/Utilities/Mechanism Configuration', 'Gravity', [40 180 80 220], ...
    'GravityVector', '[0 0 -p.g]', 'GravityVectorUnits', 'm/s^2');
solv  = add('nesl_utility/Solver Configuration', 'Solver', [40 260 80 300]);

% --- Shoulder: turn the frame so its z axis is the motor axis and -y points up ---
sh = add('sm_lib/Frames and Transforms/Rigid Transform', 'Shoulder frame', [140 100 180 140], ...
    'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+X', ...
    'RotationAngle', '-90', 'RotationAngleUnits', 'deg');
join(right(world), left(sh));
join(right(world), any1(mech));
join(right(world), any1(solv));

% --- Joints and links ---
j1 = joint('Shoulder', [300 100 350 150], 1);
j2 = joint('Elbow',    [640 100 690 150], 2);
el = add('sm_lib/Frames and Transforms/Rigid Transform', 'Elbow frame', [540 100 580 140], ...
    'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', '[0 -p.l1 0]', ...
    'TranslationCartesianOffsetUnits', 'm');
join(right(sh), left(j1));
join(right(j1), left(el));
join(right(el), left(j2));
m1 = mass('Link 1 mass', [400 200 440 240], 1);
m2 = mass('Link 2 mass', [740 200 780 240], 2);
join(right(j1), any1(m1));
join(right(j2), any1(m2));

% --- CAD shapes, one block per color ---
T = readtable(fullfile(caddir, 'parts.csv'), 'TextType', 'char', 'Delimiter', ',');
frames = struct('stand', right(sh), 'link1', right(j1), 'link2', right(j2));
col    = struct('stand', 140, 'link1', 400, 'link2', 740);
count  = struct('stand', 0, 'link1', 0, 'link2', 0);
for i = 1:height(T)
    b = T.body{i};  n = count.(b);  count.(b) = n + 1;
    pos = [0 0 40 40] + [1 0 1 0]*(col.(b) + 60*mod(n, 4)) + [0 1 0 1]*(420 + 60*floor(n/4));
    h = add('sm_lib/Body Elements/File Solid', erase(T.file{i}, '.step'), pos, ...
        'ExtGeomFileName', T.file{i}, 'UnitType', 'Custom', 'ExtGeomFileUnits', 'mm', ...
        'InertiaType', 'PointMass', 'Mass', '1e-9', 'MassUnits', 'kg', ...      % nothing, next to 0.24 kg
        'GraphicDiffuseColor', sprintf('[%g %g %g]', T.red(i), T.green(i), T.blue(i)), ...
        'GraphicOpacity', sprintf('%g', T.opacity(i)));
    join(frames.(b), any1(h));
end

% --- Sensors: x = [q1; q2; q1dot; q2dot] ---
ph1 = get_param(j1, 'PortHandles');  ph2 = get_param(j2, 'PortHandles');   % RConn: frame, angle, speed
sig   = [ph1.RConn(2) ph2.RConn(2) ph1.RConn(3) ph2.RConn(3)];
units = {'rad', 'rad', 'rad/s', 'rad/s'};
names = {'q1', 'q2', 'q1dot', 'q2dot'};
mux = add('simulink/Signal Routing/Mux', 'State', [1000 90 1005 250], 'Inputs', '4');
pm  = get_param(mux, 'PortHandles');
for i = 1:4
    s = add('nesl_utility/PS-Simulink Converter', names{i}, [900 60+40*i 930 80+40*i], 'Unit', units{i});
    ps = get_param(s, 'PortHandles');
    join(sig(i), any1(s));
    join(ps.Outport(1), pm.Inport(i));
end

% --- Controller, 1 kHz, the same block as in pendubot_closed_loop ---
ctl = add('simulink/User-Defined Functions/Level-2 MATLAB S-Function', 'Controller', [1060 150 1160 190], ...
    'FunctionName', 'sfun_pendubot_controller', 'Parameters', 'p, c');
dmx = add('simulink/Signal Routing/Demux', 'Split', [1200 140 1205 200], 'Outputs', '2');
gn  = add('simulink/Math Operations/Gain', 'Motor on', [1240 130 1290 170], 'Gain', 'motorOn');
sp  = add('nesl_utility/Simulink-PS Converter', 'Torque', [220 180 250 200], 'Unit', 'N*m');
pc = get_param(ctl, 'PortHandles');  pd = get_param(dmx, 'PortHandles');
pg = get_param(gn,  'PortHandles');  pt = get_param(sp,  'PortHandles');
join(pm.Outport(1), pc.Inport(1));
join(pc.Outport(1), pd.Inport(1));
join(pd.Outport(1), pg.Inport(1));
join(pg.Outport(1), pt.Inport(1));
join(any1(sp), ph1.LConn(2));                                              % torque into the shoulder joint

% --- Logs, one sample per control step ---
logs = {'x_log', pm.Outport(1); 'tau_log', pg.Outport(1); 'mode_log', pd.Outport(2)};
for i = 1:3
    h = add('simulink/Sinks/To Workspace', logs{i,1}, [1360 60+60*i 1430 90+60*i], ...
        'VariableName', logs{i,1}, 'SaveFormat', 'Timeseries', 'SampleTime', 'p.Ts');
    q = get_param(h, 'PortHandles');
    join(logs{i,2}, q.Inport(1));
end

set_param(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode45', 'RelTol', '1e-9', 'AbsTol', '1e-10', ...
    'MaxStep', 'p.Ts', 'StopTime', '10', 'ReturnWorkspaceOutputs', 'on', 'SimMechanicsOpenEditorOnUpdate', 'off');
save_system(mdl, file);
fprintf('Built %s with %d CAD shapes\n', file, height(T));

    function h = add(src, name, pos, varargin)
        % Library names sometimes contain a line break, so fall back to a search without it.
        dst = [mdl '/' name];
        try
            h = add_block(src, dst, 'Position', pos);
        catch
            lib   = strtok(src, '/');
            all   = find_system(lib, 'LookUnderMasks', 'all', 'FollowLinks', 'on');
            clean = regexprep(all, '\s+', ' ');
            k = find(strcmpi(clean, src), 1);
            if isempty(k), error('Library block not found: %s', src); end
            h = add_block(all{k}, dst, 'Position', pos);
        end
        if isempty(varargin), return; end
        try
            set_param(h, varargin{:});  return              % together, the controller block needs that
        catch
        end
        for a = 1:2:numel(varargin)                         % one by one, to find the one that fails
            try
                set_param(h, varargin{a}, varargin{a+1});
            catch err
                d = get_param(h, 'DialogParameters');                       % list the real names, to fix it
                if isstruct(d), f = strjoin(fieldnames(d).', ', '); else, f = ''; end
                e = '';
                if isstruct(d) && isfield(d, varargin{a}) && isfield(d.(varargin{a}), 'Enum')
                    e = strjoin(cellstr(d.(varargin{a}).Enum), ', ');
                end
                error('%s: cannot set %s = %s\n%s\nChoices: %s\nParameters: %s', ...
                    name, varargin{a}, varargin{a+1}, err.message, e, f);
            end
        end
    end

    function h = joint(name, pos, i)
        h = add('sm_lib/Joints/Revolute Joint', name, pos, ...
            'PositionTargetSpecify', 'on', 'PositionTargetValue', sprintf('x0(%d)', i), 'PositionTargetValueUnits', 'rad', ...
            'VelocityTargetSpecify', 'on', 'VelocityTargetValue', sprintf('x0(%d)', i+2), 'VelocityTargetValueUnits', 'rad/s', ...
            'DampingCoefficient', sprintf('p.b%d', i), 'DampingCoefficientUnits', 'N*m/(rad/s)', ...
            'SensePosition', 'on', 'SenseVelocity', 'on');
        if i == 1, set_param(h, 'TorqueActuationMode', 'InputTorque'); end
    end

    function h = mass(name, pos, i)
        % Only the third moment of inertia affects the motion. The first two are those of a thin bar.
        h = add('sm_lib/Body Elements/Inertia', name, pos, 'InertiaType', 'Custom', ...
            'Mass', sprintf('p.m%d', i), 'MassUnits', 'kg', ...
            'CenterOfMass', sprintf('[0 -p.r%d 0]', i), 'CenterOfMassUnits', 'm', ...
            'MomentsOfInertia', sprintf('p.I%d*[1 0.05 1]', i), 'MomentsOfInertiaUnits', 'kg*m^2');
    end

    function join(a, b), add_line(mdl, a, b, 'autorouting', 'on'); end
end

function h = left(b),  q = get_param(b, 'PortHandles'); h = q.LConn(1); end
function h = right(b), q = get_param(b, 'PortHandles'); h = q.RConn(1); end
function h = any1(b)                                    % the only physical port of a block
q = get_param(b, 'PortHandles');  h = [q.LConn q.RConn];  h = h(1);
end
