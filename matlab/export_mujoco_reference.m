% EXPORT_MUJOCO_REFERENCE
% Generate reference data for independent MuJoCo validation.
%
% q1: absolute angle from vertically UP.
% q2: relative angle to link 1.
% x = [q1; q2; q1dot; q2dot].

clear;

p = params();

rng(42);

N = 1000;

reference = zeros(N,7);

for k = 1:N

    % Random joint angles between -pi and pi.
    q = -pi + 2*pi*rand(2,1);

    % Assumed test velocities between -5 and 5 rad/s.
    qd = -5 + 10*rand(2,1);

    % Random torque within actuator limits.
    tau = -p.tauMax + 2*p.tauMax*rand();

    % Construct the state vector.
    x = [q; qd];

    % Calculate state derivative using MATLAB dynamics.
    dx = pendubot_dynamics(x,tau,p,[0;0]);

    % Extract joint accelerations.
    qdd = dx(3:4);

    % Store state, torque and acceleration.
    reference(k,:) = [x.' tau qdd.'];

end

% Export reference data.
outputDir = fullfile('..','mujoco','reference');

if ~exist(outputDir,'dir')
    mkdir(outputDir);
end

writematrix(reference, ...
    fullfile(outputDir,'accelerations.csv'));

fprintf('Exported %d acceleration test cases.\n',N);
fprintf('Reference dimensions: %d x %d\n',size(reference));

%% LQR gain, used by check_lqr.py
% Needs Control System Toolbox.

c = controller_params(p);

writematrix(c.K, ...
    fullfile(outputDir,'lqr_gain.csv'));

fprintf('Exported the LQR gain.\n\n');

%% Free-fall trajectory validation

T = 2;
h = p.Ts;
N = round(T/h);

x = zeros(4,N+1);
x(:,1) = [0.3; 0.2; 0; 0];

t = (0:N)*h;

tau = 0;
d = [0;0];

for k = 1:N

    xk = x(:,k);

    % Fourth-order Runge-Kutta integration.
    k1 = pendubot_dynamics(xk,tau,p,d);

    k2 = pendubot_dynamics( ...
        xk + h/2*k1,tau,p,d);

    k3 = pendubot_dynamics( ...
        xk + h/2*k2,tau,p,d);

    k4 = pendubot_dynamics( ...
        xk + h*k3,tau,p,d);

    x(:,k+1) = xk + ...
        h/6*(k1 + 2*k2 + 2*k3 + k4);

end

% Export time and all four state variables.
trajectory = [t.' x.'];

writematrix(trajectory, ...
    fullfile(outputDir,'free_fall.csv'));

fprintf('\nFree-fall trajectory exported.\n');
fprintf('Trajectory samples: %d\n',N+1);

disp('Final MATLAB state:');
disp(x(:,end));