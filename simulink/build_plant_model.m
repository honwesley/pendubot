function build_plant_model(overwrite)
%BUILD_PLANT_MODEL  Step 5: create simulink/pendubot_plant.slx from code.
%   build_plant_model         builds it, stops if the file already exists
%   build_plant_model(true)   rebuilds it, REPLACING any edits made by hand
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Layout: tau_cmd -> torque limit -> Plant (dynamics + integrator) -> scopes and logs.
% Controllers replace the tau_cmd block in later steps.

if nargin < 1, overwrite = false; end
simdir = fileparts(mfilename('fullpath'));
evalin('base', sprintf('run(''%s'')', fullfile(simdir, 'init_pendubot.m')));

mdl  = 'pendubot_plant';
file = fullfile(simdir, [mdl '.slx']);
if exist(file, 'file') && ~overwrite
    error('%s already exists. Use build_plant_model(true) to replace it.', file);
end
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(file, 'file'), delete(file); end

new_system(mdl);
open_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
    'FixedStep', 'p.Ts', 'StopTime', '10');

% --- Plant subsystem ---
S = [mdl '/Plant'];
add_block('built-in/Subsystem', S, 'Position', [330 95 450 185]);
add_block('built-in/Inport',  [S '/tau'],  'Position', [40 93 70 107]);
add_block('built-in/Inport',  [S '/taud'], 'Position', [40 143 70 157]);
add_block('built-in/Mux',     [S '/Mux'],  'Inputs', '[4 1 2]', 'Position', [120 30 125 170]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [S '/Dynamics'], ...
    'FunctionName', 'sfun_pendubot_dynamics', 'Parameters', 'p', 'Position', [170 75 310 125]);
add_block('built-in/Integrator', [S '/Integrator'], ...
    'InitialCondition', 'x0', 'Position', [350 80 390 120]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [S '/Energy'], ...
    'FunctionName', 'sfun_pendubot_energy', 'Parameters', 'p', 'Position', [450 155 590 205]);
add_block('built-in/Outport', [S '/x'], 'Position', [650 93 680 107]);
add_block('built-in/Outport', [S '/E'], 'Position', [650 173 680 187]);
wire(S, 'Integrator/1', 'Mux/1', '');
wire(S, 'tau/1',        'Mux/2', '');
wire(S, 'taud/1',       'Mux/3', '');
wire(S, 'Mux/1',        'Dynamics/1', '');
wire(S, 'Dynamics/1',   'Integrator/1', 'xdot');
wire(S, 'Integrator/1', 'x/1', '');
wire(S, 'Integrator/1', 'Energy/1', '');
wire(S, 'Energy/1',     'E/1', '');

% --- Top level ---
add_block('built-in/Constant', [mdl '/tau_cmd'], 'Value', 'tau_test', 'Position', [40 100 110 130]);
add_block('built-in/Saturate', [mdl '/Torque limit'], ...
    'UpperLimit', 'p.tauMax', 'LowerLimit', '-p.tauMax', 'Position', [180 100 230 130]);
add_block('built-in/Constant', [mdl '/Disturbance'], 'Value', '[0; 0]', 'Position', [180 160 230 190]);
add_block('built-in/Demux', [mdl '/Demux'], 'Outputs', '4', 'Position', [510 40 515 180]);
add_block('built-in/Gain', [mdl '/q1 to deg'], 'Gain', '180/pi', 'Position', [560 40 600 70]);
add_block('built-in/Gain', [mdl '/q2 to deg'], 'Gain', '180/pi', 'Position', [560 90 600 120]);
add_block('built-in/Mux', [mdl '/Rates'], 'Inputs', '2', 'Position', [580 140 585 180]);
add_block('simulink/Sinks/Scope', [mdl '/Scopes'], 'NumInputPorts', '5', 'Position', [720 40 780 260]);
logs = {'x_log', [560 300 640 325]; 'tau_log', [320 300 400 325]; 'E_log', [440 340 520 365]};
for k = 1:3
    add_block('simulink/Sinks/To Workspace', [mdl '/' logs{k,1}], 'VariableName', logs{k,1}, ...
        'SaveFormat', 'Timeseries', 'Position', logs{k,2});
end
wire(mdl, 'tau_cmd/1',      'Torque limit/1', '');
wire(mdl, 'Torque limit/1', 'Plant/1', 'tau [N m]');
wire(mdl, 'Disturbance/1',  'Plant/2', '');
wire(mdl, 'Plant/1',        'Demux/1', '');
wire(mdl, 'Demux/1',        'q1 to deg/1', '');
wire(mdl, 'Demux/2',        'q2 to deg/1', '');
wire(mdl, 'Demux/3',        'Rates/1', 'q1dot');
wire(mdl, 'Demux/4',        'Rates/2', 'q2dot');
wire(mdl, 'q1 to deg/1',    'Scopes/1', 'q1 [deg]');
wire(mdl, 'q2 to deg/1',    'Scopes/2', 'q2 [deg]');
wire(mdl, 'Rates/1',        'Scopes/3', 'rates [rad/s]');
wire(mdl, 'Torque limit/1', 'Scopes/4', '');
wire(mdl, 'Plant/2',        'Scopes/5', 'E [J]');
wire(mdl, 'Plant/1',        'x_log/1', '');
wire(mdl, 'Torque limit/1', 'tau_log/1', '');
wire(mdl, 'Plant/2',        'E_log/1', '');

try   % cosmetic only: stack the five scope axes
    cfg = get_param([mdl '/Scopes'], 'ScopeConfiguration');
    cfg.LayoutDimensions = [5 1];
catch err
    warning('Scope layout not set: %s', err.message);
end

save_system(mdl, file);
fprintf('Built %s\n', file);
end

function wire(sys, src, dst, name)
h = add_line(sys, src, dst, 'autorouting', 'on');
if ~isempty(name), set_param(h, 'Name', name); end
end
