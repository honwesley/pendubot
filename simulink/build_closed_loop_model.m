function build_closed_loop_model(overwrite)
%BUILD_CLOSED_LOOP_MODEL  Create pendubot_closed_loop.slx from pendubot_plant.slx.
% build_closed_loop_model(true) replaces an existing file, including hand edits.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
if nargin < 1, overwrite = false; end
simdir = fileparts(mfilename('fullpath'));
evalin('base', sprintf('run(''%s'')', fullfile(simdir, 'init_pendubot.m')));

mdl  = 'pendubot_closed_loop';
file = fullfile(simdir, [mdl '.slx']);
if exist(file, 'file') && ~overwrite
    error('%s already exists. Use build_closed_loop_model(true).', file);
end
if bdIsLoaded(mdl), close_system(mdl, 0); end
copyfile(fullfile(simdir, 'pendubot_plant.slx'), file);
open_system(file);

% Controller replaces the constant torque
delete_line(mdl, 'tau_cmd/1', 'Torque limit/1');
delete_block([mdl '/tau_cmd']);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [mdl '/Controller'], ...
    'FunctionName', 'sfun_pendubot_controller', 'Parameters', 'p, c', 'Position', [-60 95 60 135]);
add_block('built-in/Demux', [mdl '/Split'], 'Outputs', '2', 'Position', [100 90 105 140]);
add_line(mdl, 'Plant/1', 'Controller/1', 'autorouting', 'on');
add_line(mdl, 'Controller/1', 'Split/1', 'autorouting', 'on');
add_line(mdl, 'Split/1', 'Torque limit/1', 'autorouting', 'on');

% Mode: sixth scope input and a log
set_param([mdl '/Scopes'], 'NumInputPorts', '6');
add_block('simulink/Sinks/To Workspace', [mdl '/mode_log'], 'VariableName', 'mode_log', ...
    'SaveFormat', 'Timeseries', 'Position', [180 300 260 325]);
add_line(mdl, 'Split/2', 'Scopes/6', 'autorouting', 'on');
add_line(mdl, 'Split/2', 'mode_log/1', 'autorouting', 'on');

% Disturbance: [0; d2] between 1.0 and 1.1 s
delete_line(mdl, 'Disturbance/1', 'Plant/2');
delete_block([mdl '/Disturbance']);
add_block('built-in/Constant', [mdl '/d1'], 'Value', '0', 'Position', [100 170 130 190]);
add_block('simulink/Sources/Step', [mdl '/Pulse on'],  'Time', '1.0', 'Before', '0', ...
    'After', 'd2', 'SampleTime', '0', 'Position', [60 210 90 240]);
add_block('simulink/Sources/Step', [mdl '/Pulse off'], 'Time', '1.1', 'Before', '0', ...
    'After', 'd2', 'SampleTime', '0', 'Position', [60 255 90 285]);
add_block('built-in/Sum', [mdl '/Pulse'], 'Inputs', '+-', 'Position', [130 215 150 280]);
add_block('built-in/Mux', [mdl '/taud'], 'Inputs', '2', 'Position', [230 165 235 255]);
add_line(mdl, 'Pulse on/1',  'Pulse/1', 'autorouting', 'on');
add_line(mdl, 'Pulse off/1', 'Pulse/2', 'autorouting', 'on');
add_line(mdl, 'd1/1',    'taud/1', 'autorouting', 'on');
add_line(mdl, 'Pulse/1', 'taud/2', 'autorouting', 'on');
add_line(mdl, 'taud/1',  'Plant/2', 'autorouting', 'on');

save_system(mdl);
fprintf('Built %s\n', file);
end
