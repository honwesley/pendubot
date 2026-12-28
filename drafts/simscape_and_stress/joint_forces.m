function L = joint_forces(r, p)
%JOINT_FORCES  Forces and link 1 bending during a run from run_case.
% UNFINISHED DRAFT, run only in Octave so far, not in MATLAB.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% L.elbow, L.shoulder    size of the joint force [N]
% L.elbowAxial           elbow force along link 1, positive pulls it longer [N]
% L.elbowShear           elbow force across link 1 [N]
% L.axial                pull along link 1 at the shoulder [N]
% L.Mmax                 largest in-plane bending moment along link 1 [N*m]
% L.check                torque balance error at the shoulder, should be near 0 [N*m]
% Link 1's own weight and inertia are spread evenly along its length for L.Mmax.

N = numel(r.tau);
f = {'elbow','shoulder','elbowAxial','elbowShear','axial','Mmax','check'};
for i = 1:numel(f), L.(f{i}) = zeros(1, N); end
s = linspace(0, 1, 41)*p.l1;                     % positions along link 1
for k = 1:N
    x  = r.x(:,k);  tau = r.tau(k);
    xd = pendubot_dynamics(x, tau, p);
    q1 = x(1);  q12 = x(1) + x(2);  w1 = x(3);  w2 = x(3) + x(4);
    a1 = xd(3); a2 = xd(3) + xd(4);
    u1 = [sin(q1); cos(q1)];    n1 = [cos(q1); -sin(q1)];      % along and across link 1, [x; up]
    u2 = [sin(q12); cos(q12)];  n2 = [cos(q12); -sin(q12)];
    aE = p.l1*(a1*n1 - w1^2*u1);                               % elbow acceleration
    aC2 = aE + p.r2*(a2*n2 - w2^2*u2);
    aC1 = p.r1*(a1*n1 - w1^2*u1);
    g  = [0; -p.g];
    F2 = p.m2*(aC2 - g);                                       % force from link 1 on link 2
    F1 = p.m1*(aC1 - g) + F2;                                  % force from the shoulder on link 1
    L.elbow(k) = norm(F2);  L.shoulder(k) = norm(F1);
    L.elbowAxial(k) = -F2.'*u1;  L.elbowShear(k) = -F2.'*n1;   % force from link 2 on link 1
    L.axial(k) = -F1.'*u1;
    % Bending at s, from everything outboard of s (elbow force plus the spread link mass)
    ld = p.l1 - s;
    mu = p.m1/p.l1;
    M  = L.elbowShear(k)*ld + p.b2*x(4) ...
       + mu*((g.'*n1)*ld.^2/2 - a1*(p.l1^3/3 - s*p.l1^2/2 + s.^3/6));
    [~, i] = max(abs(M));
    L.Mmax(k) = M(i);
    % Torque balance of link 1 about the shoulder with its real mass properties
    L.check(k) = tau - p.b1*w1 + p.b2*x(4) + p.l1*L.elbowShear(k) + p.m1*p.r1*(g.'*n1) ...
               - (p.I1 + p.m1*p.r1^2)*a1;
end
end
