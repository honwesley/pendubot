function tau = swingup_control(x, p, c)
%SWINGUP_CONTROL  Energy swing-up torque [N*m], before the torque limit.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Picks a link 1 acceleration v that drives the energy toward p.Etop, then
% solves the equations of motion for the torque that produces it.

q1 = atan2(sin(x(1)), cos(x(1)));        % wrapped to [-pi, pi]
q1d = x(3);  q2d = x(4);
s2 = sin(x(2));  c2 = cos(x(2));  s12 = sin(x(1) + x(2));
Eerr = p.Etop - pendubot_energy(x, p);   % positive means too little energy

v = -c.kp*q1 - c.kd*q1d + Eerr*(c.ke*q1d + c.kx*q2d);
if abs(q1d) < 0.05 && abs(q2d) < 0.05 && abs(Eerr) > 0.2
    v = v + c.kick;                      % start moving from rest
end

M11 = p.a + p.d + 2*p.h*c2;  M12 = p.d + p.h*c2;  M22 = p.d;
q2dd = (-M12*v - p.h*s2*q1d^2 + p.s*s12 - p.b2*q2d)/M22;       % free elbow equation
tau  = M11*v + M12*q2dd - p.h*s2*(2*q1d*q2d + q2d^2) ...
     - p.p*sin(x(1)) - p.s*s12 + p.b1*q1d;                     % motor equation
end
