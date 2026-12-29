function rerun_all(mode)
%RERUN_ALL  Run every MATLAB and Simulink test again after a change to params.m or controller_params.m.
%   rerun_all            runs everything, about 3 hours (an estimate). Carries on if one part fails.
%                        If it was interrupted, run it again: parts that already worked are skipped.
%   rerun_all('fresh')   starts over from the first part
%
% Run from the matlab folder. Leave the lid open, the charger in and the figure windows alone.
% Saves the usual files in ../results, plus rerun_log.txt (what the parts print) and rerun_status.csv
% (which parts worked, and with which settings). A part that did not work may leave OLD result files behind,
% so check rerun_status.csv before using a number.
%
% Not included, because they come after this: quick_check and run_all_checks (their expected times must be
% updated first), check_versions (needs the new gains in the C code) and check_fresh_download.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

if nargin < 1, mode = ''; end
here = fileparts(mfilename('fullpath'));  root = fullfile(here, '..');  res = fullfile(root, 'results');
addpath(here, fullfile(root, 'simulink'), fullfile(root, 'rl'));

L = 'rerun_log.txt';  S = 'section8_log.txt';  N = 'section8_noise_motor_output.txt';
% folder, command, PASS lines it must print (NaN: not counted), text file. A * means it makes the file itself.
jobs = {
    'matlab',   'validate_plant',                             6, L       % sections 3 to 7
    'matlab',   'check_swingup',                              1, L
    'matlab',   'check_random_starts',                        1, L
    'matlab',   'check_lqr',                                  5, L
    'matlab',   'check_controllers',                          9, L
    'matlab',   'check_nmpc',                                 4, L
    'matlab',   'compare_controllers',                      NaN, L
    'simulink', 'test_simulink_plant',                        3, L
    'simulink', 'test_closed_loop',                           4, L
    'simulink', 'test_lqr_simulink',                          2, L
    'simulink', 'test_controllers_simulink',                  9, L
    'simulink', 'test_nmpc_simulink',                         3, L
    'matlab',   'run_section11',                              7, '*section11_log.txt'
    'matlab',   'export_mujoco_reference',                  NaN, L       % section 13
    'rl',       'compare_rl',                               NaN, L       % section 14
    'matlab',   'check_added_mass',                           1, L
    'matlab',   'check_app',                                  8, L
    'matlab',   'check_noise_seeds',                        NaN, N       % section 8
    'matlab',   'check_encoder_limit',                      NaN, N
    'matlab',   'check_motor_seeds',                        NaN, N
    'matlab',   'plot_noise_encoder',                       NaN, L
    'matlab',   'run_section8({''check_delay''})',              NaN, S
    'matlab',   'run_section8({''check_friction''})',           NaN, S
    'matlab',   'run_section8({''compare_controllers_real''})', NaN, S
    'matlab',   'run_section8({''recovery_map''})',             NaN, S
    'matlab',   'run_section8({''check_wrong_params''})',       NaN, S
    'matlab',   'plot_wrong_params',                        NaN, L
    'rl',       'section8_rl',                              NaN, '*rl_section8_log.txt'
    'matlab',   'compare_tuned',                            NaN, L       % section 18.1
    'matlab',   'export_tuned_gains',                       NaN, L
    'matlab',   'check_ekf',                                NaN, L       % 8.1 and 8.2, first versions
    'matlab',   'check_velocity_estimation',                NaN, L
    'matlab',   'check_sensor_noise',                       NaN, L
    'matlab',   'check_real_baseline',                      NaN, L
    'matlab',   'check_noise_sweep',                        NaN, L
    'matlab',   'check_encoder_resolution',                 NaN, L
    'matlab',   'check_motor_dynamics',                     NaN, L
    'matlab',   'check_real_scenarios',                     NaN, L
    'matlab',   'make_videos',                                4, L       % videos last
    'simulink', 'simscape_video',                           NaN, L
    'matlab',   'export_video_motions',                     NaN, L};
n = size(jobs, 1);

% --- Settings used. Results made with other settings don't count as finished ---
p = params();  c = controller_params(p);
used = sprintf('b1 %g b2 %g tauMax %g kp %g kd %g ke %g kx %g kick %g K %.6g %.6g %.6g %.6g', p.b1, p.b2, p.tauMax, ...
    c.kp, c.kd, c.ke, c.kx, c.kick, c.K);
sfile = fullfile(res, 'rerun_status.csv');  done = {};
if ~strcmp(mode, 'fresh') && exist(sfile, 'file')
    w = strsplit(fileread(sfile), sprintf('\n'));
    if strcmp(w{1}, ['settings,' used])
        for i = 3:numel(w)
            k = strsplit(w{i}, ';');
            if numel(k) > 1 && strcmp(k{2}, 'OK'), done{end+1} = k{1}; end %#ok<AGROW>
        end
    end
end
if isempty(done)                                            % a fresh start: new status file and text files
    put(sfile, 'w', sprintf('settings,%s\npart;status;minutes;PASS lines;FAIL lines;finished\n', used));
    old = {L, S, N};
    for i = 1:3, if exist(fullfile(res, old{i}), 'file'), delete(fullfile(res, old{i})); end, end
end
fprintf('Mass data: %s\nSettings: %s\n', p.massSource, used);
if ismac                                                    % keep the Mac awake while MATLAB is open
    try, system(sprintf('caffeinate -i -w %d > /dev/null 2>&1 &', feature('getpid'))); catch, end %#ok<NOCOM>
end

startDir = pwd;  back = onCleanup(@() finish(startDir)); %#ok<NASGU>
all0 = tic;  bad = {};
for i = 1:n
    name = jobs{i,2};
    if any(strcmp(done, name)), fprintf('%2d of %d  %s: already done\n', i, n, name);  continue; end
    own = jobs{i,4}(1) == '*';  logf = fullfile(res, strrep(jobs{i,4}, '*', ''));
    skip = 0;  if ~own && exist(logf, 'file'), k = dir(logf);  skip = k.bytes; end
    cd(fullfile(root, jobs{i,1}));
    evalin('base', 'clear');  close all force
    fprintf('\n##### %d of %d  %s, %.0f min so far #####\n', i, n, name, toc(all0)/60);
    if ~own, diary(logf); end
    if strcmp(jobs{i,4}, L), fprintf('\n===== %s =====\n', name); end
    t0 = tic;  stopped = false;
    try
        evalin('base', name);
    catch err
        stopped = true;  fprintf('STOPPED WITH AN ERROR: %s\n', err.message);
    end
    diary off
    txt = '';
    if exist(logf, 'file'), f = fopen(logf);  fseek(f, skip, 'bof');  txt = fread(f, [1 Inf], '*char');  fclose(f); end
    nPass = numel(regexp(txt, '^\s*PASS', 'match', 'lineanchors'));
    nFail = numel(regexp(txt, '^\s*FAIL', 'match', 'lineanchors'));
    stopped = stopped || ~isempty(regexp(txt, 'STOPPED', 'once'));
    if stopped, word = 'ERROR';
    elseif nFail > 0 || (~isnan(jobs{i,3}) && nPass ~= jobs{i,3}), word = 'CHECK';
    else, word = 'OK'; end
    if ~strcmp(word, 'OK'), bad{end+1} = sprintf('%s  %s', word, name); end %#ok<AGROW>
    put(sfile, 'a', sprintf('%s;%s;%.1f;%d;%d;%s\n', name, word, toc(t0)/60, nPass, nFail, datestr(now)));
end
fprintf('\n===== RERUN FINISHED in %.0f min: %d of %d parts OK =====\n', toc(all0)/60, n - numel(bad), n);
if ~isempty(bad)
    fprintf('ERROR means it stopped. CHECK means it finished, but a test in it did not pass.\n');
    fprintf('  %s\n', bad{:});
end
fprintf('Details: results/rerun_status.csv and results/rerun_log.txt\n');
end

function put(file, how, txt)
f = fopen(file, how);  fprintf(f, '%s', txt);  fclose(f);
end

function finish(d)
diary off
cd(d);
end
