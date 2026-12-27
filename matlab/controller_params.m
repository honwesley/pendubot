function c = controller_params(p)
%CONTROLLER_PARAMS  Gains for swing-up, capture and balance.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% All numbers here are design choices, not measurements. They come from the portfolio
% demo, except Tpredict.
% K and P are recomputed from p, so new CAD values update them automatically.
% Needs Control System Toolbox.

% --- Balance: LQR, tau = -K*z ---
c.Q = diag([10 40 1 1]);      % weights on q1, q2, q1dot, q2dot
c.R = 2;                      % weight on torque
[A, B] = pendubot_linearize(p);
[c.K, c.P] = lqr(A, B, c.Q, c.R);

% --- Energy swing-up ---
c.kp = 6;                     % pulls link 1 toward upright [1/s^2]
c.kd = 4;                     % damps link 1 [1/s]
c.ke = 80;                    % energy pumping through link 1 rate
c.kx = 8;                     % energy pumping through link 2 rate
c.kick = 8;                   % extra push when the arm is at rest [rad/s^2]

% --- Switching, on the LQR cost-to-go V = z'*P*z ---
c.Vcatch = 40;                % consider balancing when V drops below this
c.Vlose  = 120;               % balance -> swing-up when V rises above this
c.Tpredict = 0.4;             % balance only if LQR holds it in a simulation this long [s]
end
