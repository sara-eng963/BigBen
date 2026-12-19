function T = analyze_disturbances(opts)
%ANALYZE_DISTURBANCES Push-recovery metrics per controller from the hardware logs (Project Description 4.7 / rubric 1.5).
%   T = analyze_disturbances()   scores every hold in the three final batches of Hardware/Logs (see its README)
%
% During the batches the pendulum was pushed by hand while balanced. A push is detected in the log as an excursion of
% |alpha| above pushDeg (default 7 deg); regions closer than 0.5 s are one push,
% inside a STABILIZATION hold, ignoring the first 1 s after capture. The hand pushes were not time-stamped, so an event is any excursion of
% at least pushDeg (a hand push or the controller's own swing): the table says how each controller recovers from such excursions. For each event:
%   maxDevDeg   peak |alpha| of the push
%   recoverS    time from the peak until |alpha| is below bandDeg (3 deg) and stays there for 0.5 s
%   recovered   true if that happened before the hold ended (no fall, no swing-up restart)
% The table (Results/disturbance/push_recovery.csv) lists every push; the summary compares the controllers.
arguments
    opts.pushDeg (1,1) double = 7
    opts.bandDeg (1,1) double = 3
end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'Control'));
batches = struct('LQR', {{'070111_614','070153_841','070230_751','070306_822','070342_867','070419_017'}}, ...
                 'PP',  {{'072903_788','072945_939','073018_027','073054_040','073131_731','073149_239'}}, ...
                 'PID', {{'073251_814','073333_968','073410_211','073446_231','073509_176','073527_150'}});
rows = {};
for c = string(fieldnames(batches)).'
    for f = batches.(c)
        H = readtable(fullfile(root, 'Hardware', 'Logs', ['esp32_20261219_' f{1} '.csv']));
        t = H.time;  a = abs(rad2deg(mod(H.alpha + pi, 2*pi) - pi));  mode = H.mode;
        isStab = mode == 2;
        s0 = find(diff([0; isStab]) == 1);  s1 = find(diff([isStab; 0]) == -1);
        for h = 1:numel(s0)
            i0 = s0(h);  i1 = s1(h);
            if t(i1) - t(i0) < 1, continue, end
            seg = i0:i1;  ds = max(1, round(0.005 / median(diff(t))));       % look at a 5 ms grid
            tt = t(seg(1:ds:end));  aa = a(seg(1:ds:end));
            [pk, loc, st] = excursions(tt, aa, tt, opts.pushDeg);
            % not the capture transient (first 1 s of the hold)
            keep = false(size(pk));
            for q = 1:numel(pk)
                pre = tt >= tt(st(q)) - 0.3 & tt < tt(st(q));
                keep(q) = tt(st(q)) - tt(1) > 1 && nnz(pre) > 10;
            end
            pk = pk(keep);  loc = loc(keep);
            for p = 1:numel(pk)
                tp = tt(loc(p));
                after = tt >= tp;
                calm = aa < opts.bandDeg;
                % first time after the peak when alpha has been calm for 0.5 s
                k = find(after & calm, 1);  rec = NaN;  ok = false;
                while ~isempty(k)
                    if tt(k) + 0.5 <= tt(end) && all(calm(tt >= tt(k) & tt <= tt(k) + 0.5)), rec = tt(k) - tp; ok = true; break, end
                    nxt = find(after & calm & tt > tt(k) + 0.05, 1);  k = nxt;
                end
                rows(end+1, :) = {c, string(f{1}), tp, pk(p), rec, ok}; %#ok<AGROW>
            end
        end
    end
end
T = cell2table(rows, 'VariableNames', {'controller', 'log', 'tPush_s', 'maxDev_deg', 'recover_s', 'recovered'});
outDir = fullfile(root, 'Results', 'disturbance');
if ~isfolder(outDir), mkdir(outDir); end
writetable(T, fullfile(outDir, 'push_recovery.csv'));
S = groupsummary(T, 'controller', {'median', 'max'}, {'maxDev_deg', 'recover_s'});
n = groupsummary(T, 'controller', 'sum', 'recovered');
nn = groupcounts(T, 'controller');
S.pushes = nn.GroupCount;  S.recovered = n.sum_recovered;
writetable(S, fullfile(outDir, 'push_recovery_summary.csv'));
disp(S);
f = figure('Visible', 'off', 'Position', [100 100 800 380]);
ctrl = ["LQR" "PP" "PID"];  hold on;
for i = 1:3
    m = T.controller == ctrl(i);
    scatter(i + 0.12*randn(nnz(m), 1), T.maxDev_deg(m), 40, double(T.recovered(m)), 'filled');
end
colormap([0.85 0.25 0.25; 0.25 0.7 0.35]);  clim([0 1]);
set(gca, 'XTick', 1:3, 'XTickLabel', cellstr(ctrl));  ylabel('peak pendulum deviation of the push (deg)');
title('Hand pushes during balance (green = recovered inside the same hold, red = fell or restarted)');  grid on;
exportgraphics(f, fullfile(outDir, 'push_recovery.png'), 'Resolution', 150);  close(f);
end

function [pk, loc, st] = excursions(t, a, ~, thr)
%EXCURSIONS Peak, peak index and start index of each region where a exceeds thr; regions closer than 0.5 s merge.
above = a > thr;
s = find(diff([0; above(:)]) == 1);  e = find(diff([above(:); 0]) == -1);
pk = zeros(0, 1);  loc = zeros(0, 1);  st = zeros(0, 1);
k = 1;
while k <= numel(s)
    j = k;
    while j < numel(s) && t(s(j+1)) - t(e(j)) < 0.5, j = j + 1; end
    [m, i] = max(a(s(k):e(j)));
    pk(end+1, 1) = m;  loc(end+1, 1) = s(k) + i - 1;  st(end+1, 1) = s(k); %#ok<AGROW>
    k = j + 1;
end
end
