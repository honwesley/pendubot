function c = controller_params(p)
%CONTROLLER_PARAMS  Gains for swing-up, capture and balance.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% All numbers here are design choices, not measurements. They come from the portfolio
% demo, except Tpredict, the NMPC settings and kp, kd, ke and kx of the swing-up.
% K and P are recomputed from p, so new masses update LQR and fuzzy automatically.
% Needs Control System Toolbox.

c.kind = 'lqr';               % balance controller: 'lqr', 'pid', 'fuzzy' or 'nmpc'

% --- Balance: LQR, tau = -K*z ---
c.Q = diag([10 40 1 1]);      % weights on q1, q2, q1dot, q2dot
c.R = 2;                      % weight on torque
[A, B] = pendubot_linearize(p);
[c.K, c.P] = lqr(A, B, c.Q, c.R);

% --- Balance: PID on link 1 plus PD on link 2's absolute angle ---
% Positive signs are right here: pushing link 1 one way whips link 2 the other way.
% Portfolio demo gains, NOT recomputed from p. Retune if the masses change.
c.pid.kp1 = 3.2789;   c.pid.kd1 = 2.58753;   c.pid.ki1 = 2.0;
c.pid.kp2 = 25.21231; c.pid.kd2 = 3.42211;

% --- Balance: fuzzy ---
c.fuzzyScale = 30;            % input and output scale [N*m]

% --- Balance: NMPC, same Q, R and P as LQR ---
c.nmpc.Ts      = 0.01;        % time between solves [s]
c.nmpc.horizon = 0.4;         % prediction length [s]
c.nmpc.blocks  = 8;           % torque changes in the plan
c.nmpc.h       = 0.005;       % prediction step [s]
c.nmpc.iters   = 3;           % most optimizer steps per solve
c.cholP = chol(c.P);          % so that z'*P*z = sum((cholP*z).^2)
c.nMem  = c.nmpc.blocks + 2;  % controller memory: PID integral, NMPC plan, NMPC countdown

% --- Energy swing-up ---
% Gentler than the demo's kp 6, kd 4, ke 80, kx 8, which could spin link 2 more than 20 turns.
c.kp = 4;                     % pulls link 1 toward upright [1/s^2]
c.kd = 1.6;                   % damps link 1 [1/s]
c.ke = 4.6;                   % energy pumping through link 1 rate
c.kx = 3;                     % energy pumping through link 2 rate
c.kick = 8;                   % extra push when the arm is at rest [rad/s^2]

% --- Switching, on the LQR cost-to-go V = z'*P*z ---
c.Vcatch = 40;                % consider balancing when V drops below this
c.Vlose  = 120;               % balance -> swing-up when V rises above this
c.Tpredict = 0.4;             % balance only if a simulation this long says it will hold [s]
end
