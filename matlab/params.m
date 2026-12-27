function p = params()
%PARAMS  Pendubot physical parameters, limits and initial conditions (SI units).
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1  absolute angle of link 1 from vertically UP          [rad]
%   q2  angle of link 2 RELATIVE to link 1                   [rad]
%   Positive angles rotate from up (+y) toward +x (clockwise as drawn).
%   x = [q1; q2; q1dot; q2dot],  u = tau (motor torque, joint 1 only)
%   Upright: x = [0;0;0;0].  Hanging: x = [pi;0;0;0].
%   Positive tau accelerates q1 in the positive direction.

% --- Link geometry (design dimensions, 11 x 2 x 1/4 in) ---
in   = 0.0254;            % m per inch
p.l1 = 11*in;             % link 1 length [m]
p.l2 = 11*in;             % link 2 length [m]
w    = 2*in;              % link width [m]
t    = 0.25*in;           % link thickness [m]

% --- Mass, COM, inertia ---
% TODO: PLACEHOLDERS, NOT CAD VALUES. Replace all six with CAD numbers.
% Computed for a solid bar with no holes, encoder, coupling or fasteners.
rho  = 2700;              % 6061-T6 density, nominal handbook value [kg/m^3]
p.m1 = rho*p.l1*w*t;      % TODO CAD: link 1 mass [kg]
p.m2 = rho*p.l2*w*t;      % TODO CAD: link 2 mass [kg]
p.r1 = p.l1/2;            % TODO CAD: motor shaft to link 1 COM [m]
p.r2 = p.l2/2;            % TODO CAD: elbow pin to link 2 COM [m]
p.I1 = p.m1*p.l1^2/12;    % TODO CAD: link 1 inertia ABOUT ITS COM [kg*m^2]
p.I2 = p.m2*p.l2^2/12;    % TODO CAD: link 2 inertia ABOUT ITS COM [kg*m^2]
p.massSource = 'PLACEHOLDER: uniform bar estimate, not CAD';

% --- Environment and friction ---
p.g  = 9.81;              % gravity [m/s^2]
p.b1 = 0.002;             % ASSUMPTION from portfolio demo: shoulder viscous friction [N*m*s/rad]
p.b2 = 0;                 % ASSUMPTION from portfolio demo: frictionless elbow [N*m*s/rad]

% --- Actuator and timing ---
p.tauMax = 3;             % ASSUMPTION from portfolio demo: torque limit [N*m]. TODO: motor datasheet
p.Ts     = 0.001;         % design target from portfolio demo: 1 kHz control step [s]

% --- Initial conditions, x = [q1; q2; q1dot; q2dot] ---
p.x0_hang    = [pi; 0; 0; 0];            % at rest, hanging
p.x0_upright = [0; 0; 0; 0];             % at rest, upright
p.x0_balance = [deg2rad(5); 0; 0; 0];    % ASSUMPTION: 5 deg offset for balance tests

% --- Derived constants (modeling PDF, eqs. 18-20) ---
p.a = p.I1 + p.m1*p.r1^2 + p.m2*p.l1^2;
p.d = p.I2 + p.m2*p.r2^2;
p.h = p.m2*p.l1*p.r2;
p.p = (p.m1*p.r1 + p.m2*p.l1)*p.g;
p.s = p.m2*p.r2*p.g;
p.Etop = p.p + p.s;       % energy at rest upright, zero at motor shaft height [J]
end
