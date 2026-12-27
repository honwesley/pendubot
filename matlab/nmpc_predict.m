function [r, base] = nmpc_predict(z, V, p, c)
%NMPC_PREDICT  Simulate the nonlinear model ahead for several torque plans at once.
%   V: one plan per column, one row per time block, in N*m.
%   Applied torque: limit(limit(-K*z) + v). LQR keeps the prediction stable, v is
%   what the optimizer changes.
%   r: weighted residuals, one column per plan. Cost J = sum(r.^2), using the LQR
%   weights Q and R along the way and the LQR cost-to-go P at the end.
%   base: average limit(-K*z) torque in each block, same size as V.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% The dynamics below are a many-at-once copy of pendubot_dynamics, for speed.
% check_nmpc compares the two. Change both together.

n = c.nmpc;  h = n.h;
[nb, m] = size(V);
per = round(n.horizon/nb/h);                       % prediction steps per block
x = repmat(z, 1, m);
wq = sqrt(h*diag(c.Q));  wr = sqrt(h*c.R);
r = zeros(5*nb*per + 4, m);  row = 0;
base = zeros(nb, m);
for b = 1:nb
    for j = 1:per
        e = [atan2(sin(x(1:2,:)), cos(x(1:2,:))); x(3:4,:)];
        ub   = max(-p.tauMax, min(p.tauMax, -c.K*e));
        u    = max(-p.tauMax, min(p.tauMax, ub + V(b,:)));
        base(b,:) = base(b,:) + ub/per;
        r(row+(1:4),:) = repmat(wq, 1, m).*e;
        r(row+5,:)     = wr*u;
        row = row + 5;
        k1 = f(x, u, p);
        k2 = f(x + h/2*k1, u, p);
        k3 = f(x + h/2*k2, u, p);
        k4 = f(x + h*k3, u, p);
        x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    end
end
e = [atan2(sin(x(1:2,:)), cos(x(1:2,:))); x(3:4,:)];
r(row+(1:4),:) = c.cholP*e;
end

function xd = f(x, u, p)
s2 = sin(x(2,:));  c2 = cos(x(2,:));  s12 = sin(x(1,:) + x(2,:));
M11 = p.a + p.d + 2*p.h*c2;  M12 = p.d + p.h*c2;
w1 = u + p.h*s2.*(2*x(3,:).*x(4,:) + x(4,:).^2) + p.p*sin(x(1,:)) + p.s*s12 - p.b1*x(3,:);
w2 = -p.h*s2.*x(3,:).^2 + p.s*s12 - p.b2*x(4,:);
D  = M11*p.d - M12.^2;
xd = [x(3,:); x(4,:); (p.d*w1 - M12.*w2)./D; (M11.*w2 - M12.*w1)./D];
end
