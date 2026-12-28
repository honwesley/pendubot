function run_all_checks()
%RUN_ALL_CHECKS  Section 12.1: run the quick checks and stop with an error if any fail.
% Run from the matlab folder. GitHub runs this after a push (.github/workflows/tests.yml).
% validate_plant and check_lqr save their usual figures in ../results.
% quick_check leaves its variables (p, c, x0, ...) in the workspace, because Simulink reads them there.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% To add a check, add a row. The number of PASS lines catches a check that stops early or skips.

checks = {                        % script, PASS lines it must print
    'quick_check',    10
    'validate_plant',  6
    'check_lqr',       5};

n = size(checks, 1);  result = cell(n, 1);  bad = 0;
for i = 1:n
    fprintf('\n===== %s =====\n', checks{i,1});
    try
        if strcmp(checks{i,1}, 'quick_check')
            txt = evalin('base', 'evalc(''quick_check'')');    % Simulink needs p, c and x0 there
        else
            txt = run_alone(checks{i,1});
        end
        fprintf('%s', txt);
        nPass = numel(regexp(txt, '^PASS', 'match', 'lineanchors'));
        nFail = numel(regexp(txt, '^FAIL', 'match', 'lineanchors'));
        ok = nFail == 0 && nPass == checks{i,2};
        result{i} = sprintf('%d of %d passed', nPass, checks{i,2});
    catch err
        fprintf('%s\n', err.message);
        ok = false;  result{i} = ['stopped with an error: ' err.message];
    end
    if ok, result{i} = ['PASS  ' checks{i,1} ': ' result{i}];
    else,  result{i} = ['FAIL  ' checks{i,1} ': ' result{i}];  bad = bad + 1; end
end

fprintf('\n===== Summary =====\n');
fprintf('%s\n', result{:});
if bad > 0, error('pendubot:checksFailed', '%d of %d checks failed.', bad, n); end
fprintf('All %d checks passed.\n', n);
end

function txt = run_alone(name)
% Own workspace, because validate_plant starts with clear.
txt = evalc(name);
end
