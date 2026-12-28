function [xh, P] = ekf_predict(xh, P, tau, p, qa)
% EKF_PREDICT Predict state and covariance using nonlinear dynamics.
%
% q1: absolute angle from vertically UP.
% q2: relative angle to link 1.
% x = [q1; q2; q1dot; q2dot].

h = p.Ts;
d = zeros(2,1);

% Numerical Jacobian of nonlinear dynamics.
epsilon = 1e-6;
J = zeros(4,4);

for i = 1:4
    dx = zeros(4,1);
    dx(i) = epsilon;

    f_plus = pendubot_dynamics(xh + dx, tau, p, d);
    f_minus = pendubot_dynamics(xh - dx, tau, p, d);

    J(:,i) = (f_plus - f_minus) / (2*epsilon);
end

% Approximate discrete-time state transition matrix.
A = eye(4) + h*J;

% Process noise covariance.
Q = diag([0, 0, qa^2, qa^2]) * h^2;

% Predict covariance.
P = A*P*A' + Q;

% Maintain numerical symmetry.
P = (P + P') / 2;

% Predict state using RK4.
k1 = pendubot_dynamics(xh, tau, p, d);
k2 = pendubot_dynamics(xh + h/2*k1, tau, p, d);
k3 = pendubot_dynamics(xh + h/2*k2, tau, p, d);
k4 = pendubot_dynamics(xh + h*k3, tau, p, d);

xh = xh + h/6*(k1 + 2*k2 + 2*k3 + k4);

end