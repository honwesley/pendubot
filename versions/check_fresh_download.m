function check_fresh_download(part)
%CHECK_FRESH_DOWNLOAD  Section 18.3: download the project from GitHub again and run its main scripts.
%   check_fresh_download          everything except the long tests
%   check_fresh_download('long')  the long tests: noise, encoders, motor run_section8 and section8_rl, about 3 hours or more
%
% Downloads main into a new temporary folder and runs everything there, so your own files are not
% touched. Only results/fresh_download_log.txt (or fresh_download_long_log.txt) is written here.
% It clears the workspace and closes figures. Needs git and an internet connection.
% The app opens for a moment. A script counts as passed if it prints the expected number of PASS
% lines, prints no FAIL line and does not stop with an error.

if nargin < 1, part = 'short'; end
long = strcmp(part, 'long');
root = fileparts(fileparts(mfilename('fullpath')));
if long, name = 'fresh_download_long_log.txt'; else, name = 'fresh_download_log.txt'; end
logf = fullfile(root, 'results', name);

jobs = {                                        % folder, script, PASS lines it must print
    'matlab',   'quick_check',                10
    'matlab',   'validate_plant',              6
    'matlab',   'check_swingup',               1
    'matlab',   'check_random_starts',         1
    'matlab',   'check_lqr',                   5
    'matlab',   'check_controllers',           9
    'matlab',   'check_app',                   8
    'matlab',   'link_loads',                  0
    'matlab',   'export_mujoco_reference',     0
    'firmware/matlab', 'export_gains',         0
    'simulink', 'test_simulink_plant',         3
    'simulink', 'test_closed_loop',            4
    'simulink', 'test_lqr_simulink',           2
    'simulink', 'test_controllers_simulink',   9
    'simulink', 'test_nmpc_simulink',          3
    'simulink', 'build_simscape_model',        0
    'simulink', 'test_simscape',               7
    'matlab',   'check_nmpc',                  4
    'matlab',   'compare_controllers',         0
    'matlab',   'check_added_mass',            1
    'rl',       'compare_rl',                  0
    'matlab',   'make_videos',                 4
    'simulink', 'simscape_video',              0};
if long
    jobs = {'matlab', 'check_noise_seeds',    NaN      % NaN: the number of PASS lines is not checked
            'matlab', 'check_encoder_limit',  NaN
            'matlab', 'check_motor_seeds',    NaN
            'matlab', 'run_section8',         NaN
            'rl',     'section8_rl',          NaN};
end

% --- A model that is already open would be used instead of the downloaded one ---
models = {'pendubot_plant', 'pendubot_closed_loop', 'pendubot_simscape'};
for i = 1:3
    if bdIsLoaded(models{i})
        if strcmp(get_param(models{i}, 'Dirty'), 'on')
            error('%s has unsaved changes. Save or close it first.', models{i});
        end
        close_system(models{i}, 0);
    end
end

here = tempname;  mkdir(here);  fresh = fullfile(here, 'pendubot');
[st, txt] = system(sprintf('git clone --depth 1 https://github.com/honwesley/pendubot.git "%s" 2>&1', fresh));
if st ~= 0, error('The download failed: %s', txt); end
[~, commit] = system(sprintf('git --no-pager -C "%s" log -1 --format="%%h %%s"', fresh));

oldPath = path;  oldDir = pwd;
back = onCleanup(@() restore(oldPath, oldDir));
q = strsplit(path, pathsep);                    % hide your own copy of the project
q = q(strcmp(q, root) | strncmp(q, [root filesep], numel(root) + 1));
if ~isempty(q), rmpath(q{:}); end

f = fopen(logf, 'w');  closeLog = onCleanup(@() fclose(f));
say(f, sprintf('MATLAB %s\nVersion on GitHub: %s\n', version, strtrim(commit)));
result = cell(size(jobs, 1), 1);  bad = 0;  all0 = tic;
for i = 1:size(jobs, 1)
    fprintf('%2d of %d  %s ... ', i, size(jobs, 1), jobs{i,2});
    cd(fullfile(fresh, jobs{i,1}));
    evalin('base', 'clear');  t0 = tic;  stopped = '';
    try
        txt = evalin('base', sprintf('evalc(''%s'')', jobs{i,2}));      % Simulink reads the base workspace
    catch err
        txt = getReport(err, 'extended', 'hyperlinks', 'off');  stopped = ', stopped with an error';
    end
    close all force
    nPass = numel(regexp(txt, '^\s*PASS', 'match', 'lineanchors'));
    nFail = numel(regexp(txt, '^\s*(FAIL|STOPPED)', 'match', 'lineanchors'));
    ok = isempty(stopped) && nFail == 0 && (isnan(jobs{i,3}) || nPass == jobs{i,3});
    if ok, w = 'PASS'; else, w = 'FAIL';  bad = bad + 1; end
    result{i} = sprintf('%s  %-26s %2d PASS lines, %d FAIL lines, %.0f s%s', w, jobs{i,2}, nPass, nFail, toc(t0), stopped);
    fprintf('%s, %.0f s\n', w, toc(t0));
    fprintf(f, '\n===== %s =====\n%s\n', jobs{i,2}, txt);
end

% --- Do the new tables match the ones on GitHub? ---
[~, txt] = system(sprintf('git -C "%s" status --short', fresh));
fprintf(f, '\n===== Files that changed in the fresh copy =====\n%s\n', txt);
[~, txt] = system(sprintf('git -C "%s" --no-pager diff --no-color -U0 -- "*.csv" "*.h" ":!mujoco/reference/accelerations.csv"', fresh));
fprintf(f, '\n===== Changes in tables and gains =====\n%s\n', txt(1:min(end, 60000)));

say(f, sprintf('\n===== Summary =====\n'));
say(f, sprintf('%s\n', result{:}));
say(f, sprintf('%d of %d scripts passed, %.0f minutes\n', size(jobs, 1) - bad, size(jobs, 1), toc(all0)/60));
fprintf('Log: %s\nThe fresh copy is in %s\n', logf, fresh);
end

function say(f, s)
fprintf('%s', s);  fprintf(f, '%s', s);
end

function restore(p, d)
path(p);  cd(d);
end
