function m = bigben_metrics(t, theta0, alpha, u, mode, opts)
%BIGBEN_METRICS Performance metrics of one run (Project Description 4.7), simulation or hardware.
%   m = bigben_metrics(t, theta0, alpha, u, mode)
%   m = bigben_metrics(t, theta0, alpha, u, mode, tDist=4.2, VmaxSat=10)
%
% Inputs are column vectors (SI): time s, arm angle theta0 rad (0 centred), pendulum angle alpha rad
% (0 upright, wrapped to +-pi), motor voltage u in V, supervisor mode (1 swing-up, 2 stabilization,
% 3 safe stop, 4 recovery, 5 arm return). The same function scores simulation signals and hardware logs
% (Hardware/Logs/*.csv columns time, theta0, w0, alpha, w1, Vm, mode), so the two are comparable.
%
% The analysis window is the LONGEST uninterrupted stretch in STABILIZATION (the "hold"). Within it:
%   settle    time after capture until |alpha| stays below settleBand (default 2 deg) for the rest of the hold
%   rise      time after capture until |alpha| first falls below 10 % of its value at capture
%   overshoot largest excursion of alpha past zero (opposite sign to the capture value), deg
%   peakT     time after capture of the largest |alpha|
%   ssAlpha, ssArm   mean |alpha| and mean |theta0| over the last 2 s of the hold (steady-state error), deg
%   IAE, ISE, ITAE   integrals of |alpha|, alpha^2, t*|alpha| over the hold (t counted from capture), rad
%   uPeak, uRms, satPct   control effort: peak and RMS voltage, % of samples at the voltage limit
%   holdS     length of the hold, s;  nCapture  number of times the pendulum was captured
%   Disturbance (tDist given or detected): maxDev deg, recoverS s until |alpha| < settleBand again.
arguments
    t (:,1) double
    theta0 (:,1) double
    alpha (:,1) double
    u (:,1) double
    mode (:,1) double
    opts.settleBand (1,1) double = deg2rad(2)
    opts.VmaxSat (1,1) double = 10
    opts.tDist (1,1) double = NaN         % time of the push; NaN = take the largest excursion in the hold
end
alpha = mod(alpha + pi, 2*pi) - pi;
isStab = mode == 2;
starts = find(diff([0; isStab]) == 1);
stops = find(diff([isStab; 0]) == -1);
m = struct('nCapture', numel(starts), 'holdS', 0, 'tCapture', NaN, 'settleS', NaN, 'riseS', NaN, ...
    'overshootDeg', NaN, 'peakT', NaN, 'ssAlphaDeg', NaN, 'ssArmDeg', NaN, 'IAE', NaN, 'ISE', NaN, ...
    'ITAE', NaN, 'uPeak', NaN, 'uRms', NaN, 'satPct', NaN, 'maxDevDeg', NaN, 'recoverS', NaN);
if isempty(starts), return, end
[~, k] = max(t(stops) - t(starts));            % longest hold
i0 = starts(k);  i1 = stops(k);
tt = t(i0:i1) - t(i0);  a = alpha(i0:i1);  th = theta0(i0:i1);  uu = u(i0:i1);
m.tCapture = t(i0);  m.holdS = tt(end);
if numel(tt) < 3, return, end

above = find(abs(a) > opts.settleBand, 1, 'last');
if isempty(above), m.settleS = 0;
elseif above >= numel(tt), m.settleS = NaN;            % still outside the band at the end of the hold: never settled
else, m.settleS = tt(above + 1);
end
j = find(abs(a) <= 0.1*max(abs(a(1)), eps), 1);
m.riseS = ifelse(isempty(j), NaN, tt(j));
s0 = sign(a(1));  if s0 == 0, s0 = 1; end
m.overshootDeg = rad2deg(max(0, max(-s0*a)));
[~, ip] = max(abs(a));  m.peakT = tt(ip);
last2 = tt >= tt(end) - 2;
m.ssAlphaDeg = rad2deg(mean(abs(a(last2))));  m.ssArmDeg = rad2deg(mean(abs(th(last2))));
m.IAE = trapz(tt, abs(a));  m.ISE = trapz(tt, a.^2);  m.ITAE = trapz(tt, tt.*abs(a));
m.uPeak = max(abs(uu));  m.uRms = rms(uu);  m.satPct = 100*mean(abs(uu) >= opts.VmaxSat - 0.05);

% Disturbance response: from the push (or the largest excursion after the first 1.5 s) until |alpha| is back in band
tw = t(i0:i1);
if isnan(opts.tDist)
    cand = find(tt > 1.5);
    if isempty(cand), return, end
    [~, ic] = max(abs(a(cand)));  id = cand(ic);
else
    id = find(tw >= opts.tDist, 1);
end
if ~isempty(id)
    after = id:numel(tt);
    m.maxDevDeg = rad2deg(max(abs(a(after))));
    [~, ipk] = max(abs(a(after)));                                          % the peak, then the first return into the band
    back = find(abs(a(after(ipk:end))) <= opts.settleBand, 1);
    m.recoverS = ifelse(isempty(back), NaN, tt(after(ipk - 1 + back)) - tt(after(ipk)));
end
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
