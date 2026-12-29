function check_versions()
%CHECK_VERSIONS  Section 18.2: the same swing-up in MATLAB, Simulink, Simscape, MuJoCo and C.
%
% Every version starts at rest, hanging, with the same assumed masses, friction, 3 N*m limit and
% 1 ms step, and runs for 10 s. All settings come from params.m and
% controller_params.m. Run it from any folder. It takes a few minutes.
% Saves versions.csv, versions.png and versions_log.txt in ../results.
%
% Needs Simulink and Simscape Multibody for those two rows, and a C compiler for the C rows.
% The C code is built from a copy with fresh gains from export_gains, so firmware/ is not changed.
% 'C, chip' is the float code with the faster settings that section 9 chose for the microcontroller.
% They change the look-ahead and the NMPC on purpose, so that column is shown but not judged.
%
% MuJoCo runs in Python (see run_mujoco.py). Without it, the saved MuJoCo results are used.
%
% Single-precision (float) C rounds pi to a number just past straight down, so its angle reads -180 deg
% instead of +180 deg and the arm swings up the other way, with a different first push. The column
% 'MATLAB, float pi' is plain MATLAB from that rounded start, and the float C code is compared with it.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

root = fullfile(fileparts(mfilename('fullpath')), '..');
res  = fullfile(root, 'results');
addpath(fullfile(root, 'matlab'), fullfile(root, 'simulink'), fullfile(root, 'rl'), ...
    fullfile(root, 'firmware', 'matlab'), fullfile(root, 'cad', 'step', 'simscape'));
logf = fullfile(res, 'versions_log.txt');
if exist(logf, 'file'), delete(logf); end
diary(logf);  stop = onCleanup(@() diary('off'));

limit = 0.05;                                   % allowed difference in time [s], a choice (HANDOFF 18.2)
T = 10;
kinds = {'lqr', 'pid', 'fuzzy', 'nmpc', 'rl1', 'rl2', 'rl3'};
names = {'LQR', 'PID', 'Fuzzy', 'NMPC', 'Learned, seed 1', 'Learned, seed 2', 'Learned, seed 3'};
vers  = {'MATLAB', 'Simulink', 'Simscape', 'MuJoCo', 'C, double', 'MATLAB, float pi', 'C, float', 'C, chip'};
ref   = [1 1 1 1 1 6 6 6];                        % the column each one is compared with
p = params();  c = controller_params(p);
fprintf('%s\nMass data: %s\nSwing-up from hanging, %g s, torque limit %g N*m (assumption)\n\n', ...
    version, p.massSource, T, p.tauMax);
R = cell(numel(kinds), numel(vers));            % each cell: t, ang [deg], settle, final, peak
notes = {};  bad = 0;

% --- C code with gains from the current settings ---
fw = fullfile(root, 'firmware');  tmp = tempname;  mkdir(tmp);  src = fullfile(tmp, 'src');
copyfile(fullfile(fw, 'src'), src);
fresh = fullfile(src, 'pendubot_gains.h');
txt = evalc('export_gains(fresh)'); %#ok<NASGU>
[g1, gsum] = header_numbers(fresh);  g2 = header_numbers(fullfile(fw, 'src', 'pendubot_gains.h'));
if numel(g1) == numel(g2) && max(abs(g1 - g2)./max(1e-6, abs(g1))) < 1e-9
    fprintf('PASS  All %d gains in firmware/src match controller_params.m and params.m\n\n', numel(g1));
else
    fprintf('NOTE  The gains in firmware/src are out of date, so this test uses fresh ones.\n');
    fprintf('      Run export_gains in firmware/matlab before the release.\n\n');
end

% --- 1. MATLAB ---
for i = 1:numel(kinds)
    if i <= 4, r = run_case(kinds{i}, p.x0_hang, T, 0, p, p, c, true);
    else,      r = run_case_rl(load_network(['swingup_seed' kinds{i}(3)]), p.x0_hang, T, 0, p, true); end
    R{i,1} = pack(r.t, r.x, r.tau);
    if i <= 4
        r = run_case(kinds{i}, double(single(p.x0_hang)), T, 0, p, p, c, true);
        R{i,6} = pack(r.t, r.x, r.tau);
    end
end
fprintf('MATLAB done\n');

% --- 2. Simulink and Simscape: the same controller block, different arm models ---
models = {'pendubot_closed_loop', 'pendubot_simscape'};
if exist('sim', 'file') || exist('sim', 'builtin')
    for v = 1:2
        try
            load_system(fullfile(root, 'simulink', [models{v} '.slx']));
            if v == 2, set_param(models{v}, 'SimMechanicsOpenEditorOnUpdate', 'off'); end
            for i = 1:4
                ck = c;  ck.kind = kinds{i};    % the models read these from the base workspace
                vals = {'p', p; 'c', ck; 'x0', p.x0_hang; 'd2', 0; 'motorOn', 1};
                for k = 1:size(vals, 1), assignin('base', vals{k,1}, vals{k,2}); end
                out = sim(models{v}, 'StopTime', num2str(T));
                x = squeeze(out.x_log.Data);  if size(x, 1) ~= 4, x = x.'; end
                R{i,v+1} = pack(out.x_log.Time(:).', x, out.tau_log.Data(:).');
            end
            fprintf('%s done\n', vers{v+1});
        catch err
            bad = bad + 1;  notes{end+1} = sprintf('FAIL  %s did not run: %s', vers{v+1}, err.message); %#ok<AGROW>
        end
    end
else
    notes{end+1} = 'SKIP  Simulink and Simscape: Simulink is not installed';
end

% --- 3. MuJoCo: run it if Python can, otherwise use the saved results ---
py = '';
tries = {fullfile(root, '.venv', 'bin', 'python'), 'python3', '/opt/homebrew/bin/python3', '/usr/local/bin/python3'};
for k = 1:numel(tries)
    if system(sprintf('"%s" -c "import mujoco, numpy, gymnasium" > /dev/null 2>&1', tries{k})) == 0
        py = tries{k};  break;
    end
end
if ~isempty(py)
    [st, txt] = system(sprintf('"%s" "%s" "%s" 2>&1', py, fullfile(root, 'versions', 'run_mujoco.py'), src));
    if st ~= 0, bad = bad + 1;  notes{end+1} = sprintf('FAIL  run_mujoco.py stopped: %s', txt); end
else
    st = 0;  notes{end+1} = 'NOTE  MuJoCo: Python does not have the packages, so these are the saved results';
end
fm = fullfile(res, 'versions_mujoco.csv');
if st == 0 && exist(fm, 'file')
    f = fopen(fm);  M = textscan(f, '%s %f %f %f %f %f %s', 'Delimiter', ',', 'HeaderLines', 1);  fclose(f);
    A = dlmread(fullfile(res, 'versions_mujoco_angles.csv'), ',', 1, 0); %#ok<DLMRD>
    for i = 1:numel(kinds)
        k = find(strcmp(M{1}, kinds{i}));
        s = M{2}(k);  if isinf(s), s = NaN; end
        R{i,4} = struct('t', A(:,1).', 'ang', A(:, 2*k + (0:1)).'*180/pi, 'settle', s, ...
            'final', M{3}(k), 'peak', M{4}(k));
    end
    if M{5}(1) == input_bytes(root) && abs(M{6}(1) - gsum) < 1e-8*abs(gsum)
        fprintf('MuJoCo done (%s)\n', M{7}{1});
    else
        bad = bad + 1;  R(:,4) = {[]};
        notes{end+1} = 'FAIL  The saved MuJoCo results are out of date: the C code, its gains, the arm or the networks changed. Run run_mujoco.py';
    end
elseif st == 0
    bad = bad + 1;  notes{end+1} = 'FAIL  No saved MuJoCo results. Run run_mujoco.py';
end

% --- 4. C code, with the arm also in C ---
cc = '';
tries = {'cc', 'gcc', 'clang'};
for k = 1:3
    if system([tries{k} ' --version > /dev/null 2>&1']) == 0, cc = tries{k};  break; end
end
flags = {'-DPB_DOUBLE', '', '-ffp-contract=off -DPB_FAST_LOOKAHEAD -DPB_NMPC_REUSE_PREFIX -DPB_NMPC_ONE_ITER'};
column = [5 7 8];
if isempty(cc), bad = bad + 1;  notes{end+1} = 'FAIL  No C compiler found. On a Mac: xcode-select --install'; end
for v = 1:3*~isempty(cc)
    exe = fullfile(tmp, sprintf('host%d', v));
    [st, txt] = system(sprintf('%s -std=c99 -O2 %s "-I%s" "%s" "%s" -lm -o "%s" 2>&1', cc, flags{v}, ...
        src, fullfile(fw, 'host', 'pendubot_host.c'), fullfile(src, 'pendubot_control.c'), exe));
    if st ~= 0, bad = bad + 1;  notes{end+1} = sprintf('FAIL  The C code did not build: %s', txt);  break; end %#ok<AGROW>
    for i = 1:4
        bin = fullfile(tmp, 'out.bin');
        st = system(sprintf('"%s" sim %d %g %.17g 0 0 0 "%s"', exe, i-1, T, pi, bin));
        if st ~= 0, bad = bad + 1;  notes{end+1} = ['FAIL  The C code stopped with ' names{i}];  continue; end %#ok<AGROW>
        f = fopen(bin);  D = fread(f, [7 Inf], 'double');  fclose(f);
        R{i,column(v)} = pack(D(1,:), D(2:5,:), D(6,:));
    end
end
fprintf('C done\n');

rmdir(tmp, 's');

% --- 6. Table ---
fprintf('\nTime to stay within 2 deg [s]\n%-17s', '');
fprintf('%-17s', vers{:});  fprintf('\n');
fid = fopen(fullfile(res, 'versions.csv'), 'w');
fprintf(fid, 'controller,version,time_to_2deg_s,difference_s,largest_angle_difference_first_1s_rad,final_error_deg,peak_torque_Nm,compared_with\n');
worst = 0;  early = 0;  count = 0;
for i = 1:numel(kinds)
    fprintf('%-17s', names{i});
    for v = 1:numel(vers)
        r = R{i,v};
        if isempty(r), fprintf('%-17s', '-');  continue; end
        b = R{i,ref(v)};  d = r.settle - b.settle;
        e = first_second(r, b);
        ok = abs(d) <= limit && r.final < 2 && r.peak <= p.tauMax + 1e-6;     % false for NaN
        if ok || v == 8, m = ''; else, m = ' <--';  bad = bad + 1; end
        fprintf('%-17s', sprintf('%.3f%s', r.settle, m));
        fprintf(fid, '"%s","%s",%.3f,%.3f,%.3g,%.3g,%.4g,"%s"\n', names{i}, vers{v}, r.settle, d, e, r.final, r.peak, vers{ref(v)});
        if v ~= ref(v) && v < 8, worst = max(worst, abs(d));  early = max(early, e);  count = count + 1; end
    end
    fprintf('\n');
end
fclose(fid);
fprintf('\n%d runs compared with plain MATLAB from the same start\n', count);
fprintf('Largest difference in time %.3f s (limit %.2f s)\n', worst, limit);
fprintf('Largest angle difference in the first second %.2g rad\n', early);
chip = R(1:4,8);  chip = [chip{:}];  same = R(1:4,7);  same = [same{:}];
if numel(chip) == 4
    fprintf('C, chip: its times differ from C, float by %.3f s at most\n', max(abs([chip.settle] - [same.settle])));
end
fprintf('%s\n', notes{:});
if bad == 0, fprintf('PASS  Every version that ran agrees\n');
else, fprintf('FAIL  %d problems, see above\n', bad); end

% --- 7. Figure: q1, every version on top of the others ---
col = [0.72 0.72 0.72; 0.145 0.49 0.878; 0.957 0.447 0.188; 0 0.722 0.58; 0.416 0.298 0.886];
sty = {'-', '-', '--', ':', '-.'};  wid = [7 3.2 2 2.2 1.2];  use = 1:5;
fig = figure('Color', 'w', 'Position', [60 60 1200 720]);
for i = 1:5
    ax = subplot(2, 3, i);  hold(ax, 'on');  hl = [];  lab = {};
    for k = 1:5
        r = R{i,use(k)};
        if isempty(r), continue; end
        hl(end+1) = plot(ax, r.t, unwrap(r.ang(1,:)*pi/180)*180/pi, sty{k}, 'Color', col(k,:), 'LineWidth', wid(k)); %#ok<AGROW>
        lab{end+1} = vers{use(k)}; %#ok<AGROW>
    end
    grid(ax, 'on');  xlim(ax, [0 max(2, 1.4*R{i,1}.settle)]);
    title(ax, names{i});  xlabel(ax, 'Time [s]');  ylabel(ax, 'q1 [deg]');
    if i == 1, keep = hl;  keepLab = lab; end
end
ax = subplot(2, 3, 6);  pos = get(ax, 'Position');  axis(ax, 'off');
lg = legend(keep, keepLab);  set(lg, 'Position', [pos(1) pos(2)+0.12 0.2 0.2], 'FontSize', 12);
text(0, 0.1, {'Swing-up from hanging, simulation.', 'Masses, friction and torque', 'limit are assumed.'}, 'Parent', ax, 'FontSize', 11);
print(fig, fullfile(res, 'versions.png'), '-dpng', '-r150');
fprintf('Saved versions.csv, versions.png and versions_log.txt in results\n');
end

function s = pack(t, x, tau)
m = run_metrics(struct('t', t, 'x', x, 'tau', tau, 'cpu', 0), 0);
ang = atan2(sin(x(1:2,:)), cos(x(1:2,:)))*180/pi;
s = struct('t', t, 'ang', ang, 'settle', m.settle, 'final', max(abs(ang(:,end))), 'peak', max(abs(tau)));
end

function e = first_second(a, b)
% Largest difference in q1 or q2 [rad], every 10 ms up to 1 s. Later motion can drift apart, because
% a swing-up is sensitive to rounding.
e = 0;
for k = 0:0.01:1
    [~, i] = min(abs(a.t - k));  [~, j] = min(abs(b.t - k));
    d = (a.ang(:,i) - b.ang(:,j))*pi/180;
    e = max(e, max(abs(atan2(sin(d), cos(d)))));
end
end

function [v, g] = header_numbers(file)
% Every number in pendubot_gains.h, in order, and the same weighted sum as in run_mujoco.py.
s = fileread(file);
s = s(strfind(s, '#define PENDUBOT_GAINS_H'):end);
a = regexp(s, 'PB_NUM\(([^)]+)\)', 'tokens');   b = regexp(s, '#define PB_\w+ +(\d+)\s', 'tokens');
n = str2double(cellfun(@(z) z{1}, a, 'UniformOutput', false));  g = sum((1:numel(n)).*n);
v = str2double([cellfun(@(z) z{1}, a, 'UniformOutput', false), cellfun(@(z) z{1}, b, 'UniformOutput', false)]);
end

function n = input_bytes(root)
% Same sum as in run_mujoco.py.
f = {'firmware/src/pendubot_control.c', 'firmware/src/pendubot_control.h', ...
     'mujoco/pendubot.xml', 'rl/networks/swingup_seed1.csv', 'rl/networks/swingup_seed2.csv', 'rl/networks/swingup_seed3.csv'};
n = 0;
for i = 1:numel(f), h = fopen(fullfile(root, f{i}));  n = n + sum(fread(h));  fclose(h); end
end
