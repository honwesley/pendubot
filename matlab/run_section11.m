function run_section11()
%RUN_SECTION11  Link loads (11.2), then build and check the Simscape model (11.1).
% Run from the matlab folder. Everything printed is also saved in results/section11_log.txt.
here = fileparts(mfilename('fullpath'));
logf = fullfile(here, '..', 'results', 'section11_log.txt');
if exist(logf, 'file'), delete(logf); end
addpath(here, fullfile(here, '..', 'simulink'));
diary(logf);  stop = onCleanup(@() diary('off'));
fprintf('MATLAB %s\n', version);
steps = {'link_loads', 'build_simscape_model', 'test_simscape'};
for i = 1:numel(steps)
    fprintf('\n===== %s =====\n', steps{i});
    try
        t0 = tic;  evalin('base', steps{i});
        fprintf('Finished in %.0f s\n', toc(t0));
    catch err
        fprintf('STOPPED: %s\n', getReport(err, 'extended', 'hyperlinks', 'off'));
        if i > 1, break; end                 % the test needs the model
    end
end
fprintf('\nSection 11 run finished. Log: results/section11_log.txt\n');
end
