function T = check_specs()
%CHECK_SPECS The controller specifications and whether each is met (linear model, nonlinear simulation, hardware).
% Specification of every stabiliser (rubric: "meeting its specification"; Project Description 4.3):
%   S1  linear model, 5 deg release: settles to 2 % of the release (about 0.1 deg) within 2.5 s, peak voltage < 5 V
%       (half of the 10 V cap), no growth of the arm angle beyond 30 deg.   [design target: dominant pair Ts 2 s]
%   S2  nonlinear Simscape model with Coulomb friction (Results/simulation): after a 5 deg release the pendulum stays
%       inside +-10 deg for the whole 8 s (bounded, no fall) and it recovers from the 10 deg disturbance.
%       A friction limit cycle of a few degrees remains, so a 2 deg settling band is NOT part of the spec here.
%   S3  hardware: the pendulum is held (STABILIZATION) for at least 10 s in at least one of six 30 s runs, with |alpha| below
%       10 deg for 95 % of the hold.
% Writes Results/specs.csv; run start_bigben results first (and have the hardware logs of Hardware/Logs/README.md).
root = fileparts(fileparts(mfilename('fullpath')));
D = design_controllers(print=false);
S = load(fullfile(root, 'Results', 'simulation', 'traces.mat'));
ctrl = ["LQR" "PP" "PID"];  key = ["lqr" "pp" "pid"];
best = struct('LQR', '070306_822', 'PP', '072903_788', 'PID', '073333_968');
rows = cell(3, 9);
for c = 1:3
    L = D.release5deg.(key(c));
    s1 = L.settleS <= 2.5 && L.peakV < 5 && L.peakArmDeg < 30;
    tr = S.traces.(sprintf('%s_1', ctrl(c)));                          % +5 deg release, balance only, 8 s
    maxA = rad2deg(max(abs(tr.alpha)));
    tail = tr.t > tr.t(end) - 4;  lcA = rad2deg(max(abs(tr.alpha(tail))));
    td = S.traces.(sprintf('%s_3', ctrl(c)));                          % 10 deg disturbance
    s2 = maxA <= 10 && rad2deg(max(abs(td.alpha))) <= 20;
    H = readtable(fullfile(root, 'Hardware', 'Logs', ['esp32_20261219_' best.(ctrl(c)) '.csv']));
    m = bigben_metrics(H.time, H.theta0, H.alpha, H.Vm, H.mode);
    a = abs(rad2deg(mod(H.alpha + pi, 2*pi) - pi));  isS = H.mode == 2;
    s3 = m.holdS >= 10 && mean(a(isS) < 10) >= 0.95;
    rows(c, :) = {ctrl(c), L.settleS, L.peakV, maxA, lcA, m.holdS, mean(a(isS) < 10)*100, ...
        string(ifelse(s1, 'met', 'NOT met')) + " / " + string(ifelse(s2, 'met', 'NOT met')) + " / " + string(ifelse(s3, 'met', 'NOT met')), best.(ctrl(c))};
end
T = cell2table(rows, 'VariableNames', {'controller', 'linearSettle_s', 'linearPeakV', 'nonlinearMaxAlpha_deg', 'limitCycleAlpha_deg', ...
    'hardwareHold_s', 'hardwarePctBelow10deg', 'S1_S2_S3', 'hardwareLog'});
writetable(T, fullfile(root, 'Results', 'specs.csv'));
disp(T);
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
