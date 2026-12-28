function tau = rl_torque(x, net)
%RL_TORQUE  Torque [N*m] from the trained network. net comes from load_network().
%   Two hidden layers of 64 with max(0, .), then tanh scaled to the 3 N*m limit used in training.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
y = [sin(x(1)); cos(x(1)); sin(x(2)); cos(x(2)); x(3)/10; x(4)/20];
y = max(0, net.W1*y + net.b1);
y = max(0, net.W2*y + net.b2);
tau = 3*tanh(net.W3*y + net.b3);
end
