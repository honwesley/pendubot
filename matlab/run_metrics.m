function m = run_metrics(r, tPulseEnd)
%RUN_METRICS  Metrics for one run. Angles in degrees. tPulseEnd = 0 if no pulse.
%   r has t (1-by-N+1), x (4-by-N+1), tau (1-by-N) and cpu (1-by-N, seconds).
%   NaN means the run did not settle.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
band = 2;                                             % settling band [deg], a choice
ang  = atan2(sin(r.x(1:2,:)), cos(r.x(1:2,:)))*180/pi;
worst = max(abs(ang));
last = find(worst > band, 1, 'last');
if isempty(last), m.settle = 0;
elseif last == numel(r.t), m.settle = NaN;            % NaN means did not settle
else, m.settle = r.t(last+1); end
m.recovery  = max(0, m.settle - tPulseEnd);
if isnan(m.settle), m.recovery = NaN; end
m.peak1     = max(abs(ang(1,:)));
m.peak2     = max(abs(ang(2,:)));
s0 = sign(ang(1,1));
m.overshoot = max([0, -s0*ang(1,:)])*(s0 ~= 0);       % link 1, past upright
m.sse       = mean(worst(r.t >= r.t(end) - 1));       % last 1 s
m.tauPeak   = max(abs(r.tau));
m.tauRms    = sqrt(mean(r.tau.^2));
m.cpuMed    = median(r.cpu)*1e6;                      % [us]
m.cpuMax    = max(r.cpu)*1e6;
end
