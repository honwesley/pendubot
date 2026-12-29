function c = controller_params_tuned(p, kind)
%CONTROLLER_PARAMS_TUNED  Tuned gains for one controller, section 18.1.
%   kind: 'lqr', 'pid', 'fuzzy' or 'nmpc'. Each one has its own balance gains, switching limits
%   and swing-up gains. They were searched for the shortest settling time that keeps most of the robustness.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% controller_params holds the default gains and is not changed by this file.
% Every number comes from a computer search on simulated starts that are NOT the 150 test starts.
% The numbers fit the assumed masses and friction in params.m. Tune again if those change.

c = controller_params(p);
c.kind = kind;
t = tuned_values();
g = t.(kind);
s = g.swing;                              % energy swing-up
c.kp = s(1);  c.kd = s(2);  c.ke = s(3);  c.kx = s(4);  c.kick = s(5);
c.Q = diag(g.Q);  c.R = g.R;              % K and P are recomputed from p
[A, B] = pendubot_linearize(p);
[c.K, c.P] = lqr(A, B, c.Q, c.R);
c.cholP = chol(c.P);
c.Vcatch = g.catch(1);  c.Vlose = g.catch(2);  c.Tpredict = g.catch(3);
if isfield(g, 'pid')
    c.pid = struct('kp1', g.pid(1), 'kd1', g.pid(2), 'kp2', g.pid(3), 'kd2', g.pid(4), 'ki1', g.pid(5));
end
if isfield(g, 'scale'), c.fuzzyScale = g.scale; end
if isfield(g, 'K'), c.K = g.K; end         % NMPC only: the gain inside its prediction and its look-ahead
end

function t = tuned_values()
% Search results, rounded. swing = [kp kd ke kx kick]. catch = [Vcatch Vlose Tpredict].
% V uses each controller's own Q and R, so its limits can't be compared between controllers.
t.lqr   = struct('Q', [15.2 12.9 0.25 0.464],   'R', 2, 'catch', [31.8 31.8 0.56], ...
                 'swing', [3.44 16.8 232 17.5 3.26]);
t.pid   = struct('Q', [6.43 11 0.292 0.201],    'R', 2, 'catch', [42.2 42.2 0.24], ...  % Q and R only set V here
                 'swing', [22.1 18.5 77.9 15.1 13], ...
                 'pid', [1.1 1.09 10.1 1.35 0.0679]);        % kp1, kd1, kp2, kd2, ki1
t.fuzzy = struct('Q', [6 18.8 0.222 0.324],     'R', 2, 'catch', [75.3 75.3 0.64], ...
                 'swing', [4.38 25.5 104 19.6 11.2], 'scale', 114);
t.nmpc  = struct('Q', [14.2 93.2 0.355 0.583],  'R', 6, 'catch', [229 806 0.24], ...
                 'swing', [7.09 11.6 35.2 7.69 4.27], ...
                 'K', [-15.5 -17.4 -3.41 -2.05]);            % inner gain, NOT recomputed from p
end
