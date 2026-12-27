function tau = fuzzy_torque(z, c)
%FUZZY_TORQUE  25-rule Mamdani-type controller, min AND, weighted-average output.
%
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

S  = c.fuzzyScale;                                        % scale [N*m]
e  = max(-1, min(1, -(c.K(1)*z(1) + c.K(2)*z(2))/S));     % combined angle error
de = max(-1, min(1, -(c.K(3)*z(3) + c.K(4)*z(4))/S));     % combined rate error
in = [-1 -0.4 0 0.4 1];                                   % NB NS ZE PS PB peaks
out = [-1 -0.5 0 0.5 1];                                  % output label values
rule = [1 1 1 2 3; 1 1 2 3 4; 1 2 3 4 5; 2 3 4 5 5; 3 4 5 5 5];  % row e, column de
w = min(member(e, in).', member(de, in));                 % 5x5 rule strengths
tau = S*sum(sum(w.*out(rule)))/sum(w(:));
end

function m = member(v, pk)
% Triangles with peaks at pk. Neighbouring triangles cross at 0.5.
m = zeros(1, 5);
i = find(v >= pk(1:4) & v <= pk(2:5), 1);
f = (v - pk(i))/(pk(i+1) - pk(i));
m(i) = 1 - f;  m(i+1) = f;
end
