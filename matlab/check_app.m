function check_app(kinds)
%CHECK_APP  Section 12.2: the app gives the same results as the scripts, for all four controllers.
%   check_app            all four, 8 PASS lines
%   check_app({'lqr'})   only the ones listed
% Run from the matlab folder. Opens the app, sets its controls, presses Run, and compares every
% state and torque with a direct run_case call. Saves ../results/app.png.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% The second test's settings are test choices.

if nargin < 1, kinds = {'lqr', 'pid', 'fuzzy', 'nmpc'}; end
p = params();
app = pendubot_app();
app.speed.Value = 0;                                   % no animation
passed = 0;
for i = 1:numel(kinds)
    app.kind.Value = kinds{i};

    % 1. Swing-up with the standard settings, as in quick_check
    set_app(true, 180, 0, 0, p.tauMax, 7);
    direct = run_case(kinds{i}, p.x0_hang, 7, 0, p, p, controller_params(p), true);
    passed = passed + compare(app, direct, kinds{i}, 'swing-up');

    % 2. Balance only, with every setting changed
    set_app(false, 10, 0.05, 0.1, 2, 4);
    q = p;  q.tauMax = 2;
    direct = run_case(kinds{i}, [10*pi/180; 0; 0; 0], 4, 0.05, q, add_tip_mass(q, 0.1), controller_params(q), false);
    passed = passed + compare(app, direct, kinds{i}, 'all settings changed');
end
fprintf('\n%d of %d checks passed.\n', passed, 2*numel(kinds));

% Picture of the app after a standard LQR swing-up
app.kind.Value = 'lqr';
set_app(true, 180, 0, 0, p.tauMax, 8);
app.run.ButtonPushedFcn([], []);
drawnow;
file = fullfile(fileparts(mfilename('fullpath')), '..', 'results', 'app.png');
exportapp(app.fig, file);
fprintf('Saved %s\n', file);

    function set_app(swing, angle, push, mass, limit, time)
        app.swing.Value = swing;  app.angle.Value = angle;  app.push.Value = push;
        app.mass.Value = mass;    app.limit.Value = limit;  app.time.Value = time;
    end
end

function ok = compare(app, direct, kind, name)
app.run.ButtonPushedFcn([], []);
r = app.fig.UserData.r;  m = run_metrics(direct, 0);
ok = isequal(r.x, direct.x) && isequal(r.tau, direct.tau);
if ok, word = 'PASS'; else, word = 'FAIL'; end
fprintf('%s  %-5s %-21s same as run_case, settles at %.2f s\n', word, kind, [name ':'], m.settle);
end
