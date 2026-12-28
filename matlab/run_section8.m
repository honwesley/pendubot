function run_section8(tests)
%RUN_SECTION8  Run the 8.3 to 8.6 tests one after another and save what they print.
%   run_section8                      all five, about 1 to 2 hours
%   run_section8({'check_delay'})     only the ones you name
% Text goes to ../results/section8_log.txt. If one test stops with an error, the rest still run.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

if nargin < 1
    tests = {'check_delay', 'check_friction', 'compare_controllers_real', 'recovery_map', 'check_wrong_params'};
end
diary(fullfile(fileparts(mfilename('fullpath')), '..', 'results', 'section8_log.txt'));
stop = onCleanup(@() diary('off'));
for i = 1:numel(tests)
    fprintf('\n===== %s, %d of %d, started %s =====\n', tests{i}, i, numel(tests), datestr(now));
    t0 = tic;
    try
        run_one(tests{i});
        fprintf('===== %s finished in %.1f min =====\n', tests{i}, toc(t0)/60);
    catch err
        fprintf('===== %s STOPPED WITH AN ERROR: %s =====\n', tests{i}, err.message);
    end
end
end

function run_one(name)
eval(name);                                                 % each test gets its own clean workspace
end
