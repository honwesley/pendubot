function p = params_cad()
%PARAMS_CAD  Same as params(), but with the masses estimated from the draft CAD.
% UNFINISHED DRAFT, run only in Octave so far, not in MATLAB.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% ESTIMATES, not measurements. The CAD has assumed motor, encoder, coupling and
% bracket sizes. See cad/CAD_NOTES.md. Values are from cad/mass_properties.csv,
% rows "all, with placeholder guesses". The motor rotor is not included.

p = params();
p.m1 = 0.5765;            % link 1 with hub, elbow bearings and encoder 2 [kg]
p.r1 = 0.1467;            % motor shaft to its center of mass [m]
p.I1 = 0.008302;          % inertia about its center of mass [kg*m^2]
p.m2 = 0.3449;            % link 2 with elbow shaft and coupling [kg]
p.r2 = 0.1051;            % elbow to its center of mass [m]
p.I2 = 0.003331;          % inertia about its center of mass [kg*m^2]
p.massSource = 'ESTIMATE from draft CAD with assumed parts, not measured';

% Derived constants, same formulas as params()
p.a = p.I1 + p.m1*p.r1^2 + p.m2*p.l1^2;
p.d = p.I2 + p.m2*p.r2^2;
p.h = p.m2*p.l1*p.r2;
p.p = (p.m1*p.r1 + p.m2*p.l1)*p.g;
p.s = p.m2*p.r2*p.g;
p.Etop = p.p + p.s;
end
