function check_section9()
%CHECK_SECTION9  Rebuild the C controllers with the current gains and run every section 9 computer test.
% Run from firmware/matlab. Needs a C compiler (cc) and python3. Takes a few minutes.
% Rewrites ../src/pendubot_gains.h and saves the full output in ../../results/section9_checks.txt.
%
% The emulated chip tests are separate: python3 emulator_replay/check.py

here = fileparts(mfilename('fullpath'));  fw = fullfile(here, '..');
start = pwd;  back = onCleanup(@() cd(start));
cd(here);

export_gains();

% --- 1. Build ---
fast = '-DPB_FAST_LOOKAHEAD';  reuse = [fast ' -DPB_NMPC_REUSE_PREFIX'];
builds = {                         % name, compile options
    'float',         ''
    'double',        '-DPB_DOUBLE'
    'medium',        '-DPB_MEDIUM_LOOKAHEAD'
    'fast',          fast
    'nmpc_reuse',    reuse
    'nmpc_one_iter', [reuse ' -DPB_NMPC_ONE_ITER']};
for i = 1:size(builds, 1)
    sh('cd "%s" && cc -std=c99 -O2 %s -Isrc host/pendubot_host.c src/pendubot_control.c -lm -o host/pendubot_%s', ...
        fw, builds{i,2}, builds{i,1});
end

% --- 2. Reference torques from the MATLAB controllers ---
fprintf('Making the reference torques. This is the slow part.\n');
cd(fullfile(fw, 'compare_with_octave'));  [txt, ok] = alone('make_reference');  cd(here);
assert(ok, '%s', txt);

% --- 3. Swing-ups from hanging, for the two swing-up tests ---
dirs = {'float', '/tmp/pendubot_swingup'; 'fast', '/tmp/pendubot_swingup_fast'};
for i = 1:2
    sh('mkdir -p "%s"', dirs{i,2});
    for k = 0:3
        sh('"%s/host/pendubot_%s" sim %d 10 %.17g 0 0 0 "%s/controller_%d.bin"', ...
            fw, dirs{i,1}, k, pi, dirs{i,2}, k);
    end
end

% --- 4. Tests ---
tests = {                          % script, PASS lines it must print
    'check_c_controllers',        8
    'check_c_swingup',            4
    'check_fast_swingup',         4
    'check_fast_random_starts', 240
    'check_nmpc_iterations',     40
    'check_push.py',              2};
n = size(tests, 1);  line = cell(n, 1);  bad = 0;  log = '';
for i = 1:n
    fprintf('Running %s\n', tests{i,1});
    if strcmp(tests{i,1}, 'check_push.py')
        [status, txt] = system(sprintf('cd "%s" && python3 host/check_push.py', fw));
        ok = status == 0;
    else
        [txt, ok] = alone(tests{i,1});
    end
    good = numel(regexp(txt, '\<PASS\>'));
    ok = ok && good == tests{i,2} && isempty(regexp(txt, '\<FAIL\>', 'once'));
    if ok, word = 'PASS'; else, word = 'FAIL';  bad = bad + 1; end
    line{i} = sprintf('%s  %-25s %3d of %d', word, tests{i,1}, good, tests{i,2});
    log = sprintf('%s\n===== %s =====\n%s', log, tests{i,1}, txt);
end

if exist('OCTAVE_VERSION', 'builtin'), tool = 'Octave'; else, tool = 'MATLAB'; end
summary = sprintf('%s\n', ['Section 9 computer tests, references from ' tool], line{:});
f = fopen(fullfile(fw, '..', 'results', 'section9_checks.txt'), 'w');
fprintf(f, '%s%s', summary, log);
fclose(f);
fprintf('\n%s', summary);
if bad > 0, error('pendubot:section9Failed', '%d of %d tests failed.', bad, n); end
fprintf('All %d tests passed. Full output: results/section9_checks.txt\n', n);
end

function [txt, ok] = alone(name)
% Own workspace, because the test scripts start with clear. Keeps the output if the script stops.
txt = evalc(['try, ' name ', catch err, fprintf(''STOPPED: %s\n'', err.message), end']);
ok = isempty(strfind(txt, 'STOPPED: ')); %#ok<STREMP>
end

function out = sh(varargin)
cmd = sprintf(varargin{:});
[status, out] = system(cmd);
assert(status == 0, 'This command failed:\n%s\n%s', cmd, out);
end
