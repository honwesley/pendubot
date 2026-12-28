function [xh, P] = ekf_update(xh, P, y, R)
% EKF_UPDATE Correct state using encoder measurements.
%
% q1: absolute angle from vertically UP.
% q2: relative angle to link 1.
% x = [q1; q2; q1dot; q2dot].

H = [1 0 0 0;
    0 1 0 0];

% Measurement residual (innovation).
e = y - H*xh;

% Wrap angular errors to [-pi, pi].
e = atan2(sin(e), cos(e));

% Innovation covariance.
S = H*P*H' + R;

% Kalman gain.
K = (P*H') / S;

% Correct the estimated state.
xh = xh + K*e;

% Update covariance using the Joseph form.
I = eye(4);
P = (I-K*H)*P*(I-K*H)' + K*R*K';

end