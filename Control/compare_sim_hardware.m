function T = compare_sim_hardware(opts)
%COMPARE_SIM_HARDWARE Simulation versus experiment for the three controllers (rubric: "simulation vs experiment").
%   T = compare_sim_hardware()
%
% The simulated swing-up run of each controller (Results/simulation/traces.mat, run start_bigben results first) is
% compared with the hardware runs of that controller (ids below, indexed in Hardware/Logs/README.md), all scored by
% bigben_metrics.m. Output in Results/sim_vs_hw:
%   <ctrl>_clear.png        ONE hardware run against the simulation: the run whose swing-up is closest to the simulation
%                           (smallest sum of the pendulum-angle and arm-angle rms differences over the first 2.5 s of swing-up)
%                           among the runs that held at least 10 s. The figure subtitle states the rule and the differences.
%                           Left: the swing-up (t = 0 at its start). Right: the balance after the catch (t = 0 at the catch).
%                           Rows: pendulum angle, arm angle, motor voltage (40 ms average).
%   sim_vs_hw_hold_stats.png  every hardware run (dots, bar = median) against the simulation (diamond)
%   sim_vs_hw_metrics.csv     the numbers behind both figures
% A balance on the real rig is a noisy limit cycle (friction, dead zone, encoder quantisation, filtered velocity), so traces
% cannot match sample by sample; the swing-up can be compared directly, the hold by its statistics.
arguments
    opts.outDir (1,1) string = ""
end
root = fileparts(fileparts(mfilename('fullpath')));
ids = struct('LQR', ["070111_614" "070153_841" "070230_751" "070306_822" "070342_867" "070419_017" "110643_157" "110755_066" "110916_681"], ...
             'PP',  ["072903_788" "072945_939" "073018_027" "073054_040" "073131_731" "073149_239"], ...
             'PID', ["073251_814" "073333_968" "073410_211" "073446_231" "073509_176" "073527_150" "110718_483" "110840_278"]);
minHold = 10;                                                    % s, a run must hold at least this long to be shown
simFile = fullfile(root, 'Results', 'simulation', 'traces.mat');
assert(isfile(simFile), 'Run start_bigben results first (it writes Results/simulation/traces.mat).');
S = load(simFile).traces;
outDir = opts.outDir;  if outDir == "", outDir = fullfile(root, 'Results', 'sim_vs_hw'); end
if ~isfolder(outDir), mkdir(outDir); end

rows = {};  ctrls = string(fieldnames(ids)).';
for c = ctrls
    s = S.(sprintf('%s_4', c));                                  % simulated swing-up run (test 4)
    bestScore = inf;  nRun = 0;
    for id = ids.(c)
        H = readtable(fullfile(root, 'Hardware', 'Logs', sprintf('esp32_20261219_%s.csv', id)));
        rw = rowOf(c, id, H.time, H.theta0, H.alpha, H.Vm, H.mode);
        rows(end+1, :) = rw; %#ok<AGROW>
        nRun = nRun + 1;
        [sc, dA, dT] = swingScore(s, H);
        if rw{6} >= minHold && sc < bestScore, bestScore = sc; Hbest = H; idBest = id; dBest = [dA dT]; end
    end
    rows(end+1, :) = rowOf(c, "simulation", s.t, s.q0, s.alpha, s.V, s.mode); %#ok<AGROW>
    clearFigure(c, idBest, Hbest, s, fullfile(outDir, sprintf('%s_clear.png', c)), nRun, dBest);
end
T = cell2table(rows, 'VariableNames', {'controller', 'source', 'swingUpToCapture_s', 'armAtCapture_deg', 'armMaxSwingUp_deg', ...
    'hold_s', 'alphaRms_deg', 'uRms_V', 'sat_pct', 'armMaxHold_deg', 'settle_s', 'IAE', 'uPeak_V'});
writetable(T, fullfile(outDir, 'sim_vs_hw_metrics.csv'));

% Statistics figure: each hardware run is a dot, the hardware median a bar, the simulation a black diamond
f = figure('Visible', 'off', 'Position', [100 100 1000 600]);  theme(f, 'light');
tl = tiledlayout(f, 2, 2);  title(tl, 'Hold statistics: hardware runs (dots, bar = median) vs simulation (diamond)');
cols = {'hold_s', 'alphaRms_deg', 'uRms_V', 'armMaxHold_deg'};  ttl = {'hold time (s)', 'pendulum rms in hold (deg)', 'motor rms in hold (V)', 'arm max in hold (deg)'};
for q = 1:4
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); title(ax, ttl{q});
    for i = 1:numel(ctrls)
        h = T.(cols{q})(T.controller == ctrls(i) & T.source ~= "simulation");  sm = T.(cols{q})(T.controller == ctrls(i) & T.source == "simulation");
        bar(ax, i, median(h, 'omitnan'), 0.5, 'FaceColor', [0.95 0.8 0.65], 'EdgeColor', 'none');
        plot(ax, i + 0.12*(rand(size(h)) - 0.5), h, 'o', 'Color', [0.85 0.4 0.1], 'MarkerFaceColor', [0.85 0.4 0.1]);
        plot(ax, i, sm, 'kd', 'MarkerSize', 9, 'MarkerFaceColor', 'k');
    end
    set(ax, 'XTick', 1:numel(ctrls), 'XTickLabel', cellstr(ctrls));
end
exportgraphics(f, fullfile(outDir, 'sim_vs_hw_hold_stats.png'), 'Resolution', 150);  close(f);
disp(T);
end

function clearFigure(c, id, H, s, file, nRun, dBest)
% one hardware run against the simulation: swing-up (left) and balance after the catch (right)
hw = grid1ms(H.time, H.theta0, H.alpha, H.Vm, H.mode);  sm = grid1ms(s.t, s.q0, s.alpha, s.V, s.mode);
msim = bigben_metrics(s.t, s.q0, s.alpha, s.V, s.mode);  mhw = bigben_metrics(H.time, H.theta0, H.alpha, H.Vm, H.mode);
f = figure('Visible', 'off', 'Position', [100 100 1150 800]);  theme(f, 'light');
tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('%s controller: simulation vs real pendulum (hardware run %s)', c, strrep(id, '_', '-')), 'FontWeight', 'bold');
subtitle(tl, sprintf(['Hardware run chosen as the closest of %d to the simulation (first 2.5 s of swing-up: pendulum %.1f deg, arm %.1f deg rms difference; only runs holding >= 10 s considered).\n' ...
    'Hold: simulation %.1f s, hardware %.1f s.  The real motor voltage chatters about +-10 V (rms %.1f V); the curve shows its 40 ms average.'], ...
    nRun, dBest(1), dBest(2), msim.holdS, mhw.holdS, mhw.uRms), 'FontSize', 9);
cols = {[0 0.3 0.7], [0.85 0.33 0.10]};                          % simulation blue, hardware orange
for side = 1:2
    for src = 1:2
        if src == 1, d = sm; else, d = hw; end
        if side == 1, t = d.t - d.t(find(d.mode == 1, 1)); else, t = d.t - d.t(find(d.mode == 2, 1)); end
        ax = nexttile(tl, side);      hold(ax, 'on'); grid(ax, 'on');
        if side == 1, plot(ax, t, abs(d.alpha), 'Color', cols{src}, 'LineWidth', 1.8); else, plot(ax, t, d.alpha, 'Color', cols{src}, 'LineWidth', 1.1); end
        ax = nexttile(tl, 2 + side);  hold(ax, 'on'); grid(ax, 'on');  plot(ax, t, d.th0, 'Color', cols{src}, 'LineWidth', 1.6);
        ax = nexttile(tl, 4 + side);  hold(ax, 'on'); grid(ax, 'on');  plot(ax, t, movmean(d.V, 40), 'Color', cols{src}, 'LineWidth', 1.4);
    end
end
ax = nexttile(tl, 1); ylabel(ax, 'angle from upright (deg)'); title(ax, 'SWING-UP: pendulum (0 = upright, 180 = hanging)'); xlim(ax, [0 2.5]); ylim(ax, [0 190]);
legend(ax, {'simulation', 'hardware'}, 'Location', 'northeast');
ax = nexttile(tl, 3); ylabel(ax, 'arm angle (deg)'); xlim(ax, [0 2.5]); ylim(ax, [-170 170]); yline(ax, [-145 145], '--', 'Color', [0.5 0.5 0.5]);
ax = nexttile(tl, 5); ylabel(ax, 'motor voltage (V, 40 ms average)'); xlabel(ax, 'time since swing-up started (s)'); xlim(ax, [0 2.5]); ylim(ax, [-10 10]);
ax = nexttile(tl, 2); title(ax, 'BALANCE after the catch: pendulum angle'); ylabel(ax, 'alpha (deg)'); xlim(ax, [0 12]); ylim(ax, [-15 15]); yline(ax, [-2 2], ':', 'Color', [0.4 0.4 0.4]);
ax = nexttile(tl, 4); ylabel(ax, 'arm angle (deg)'); xlim(ax, [0 12]); ylim(ax, [-170 170]); yline(ax, [-145 145], '--', 'Color', [0.5 0.5 0.5]);
ax = nexttile(tl, 6); ylabel(ax, 'motor voltage (V, 40 ms average)'); xlabel(ax, 'time since the catch (s)'); xlim(ax, [0 12]); ylim(ax, [-10 10]);
exportgraphics(f, file, 'Resolution', 150);  close(f);
end

function [score, dAlpha, dArm] = swingScore(s, H)
% rms difference between hardware and simulation over the first 2.5 s of swing-up (pendulum angle from upright, arm angle)
score = inf;  dAlpha = NaN;  dArm = NaN;
j1 = find(H.mode == 1, 1);  j2 = find(H.mode == 2, 1);  i1 = find(s.mode == 1, 1);
if isempty(j1) || isempty(j2) || isempty(i1), return; end
tg = (0:0.001:2.5).';
[ts, iu] = unique(s.t);  [th, ju] = unique(H.time);
wrap = @(a) abs(mod(a + pi, 2*pi) - pi);
sa = rad2deg(wrap(interp1(ts, unwrap(s.alpha(iu)), tg + s.t(i1), 'linear', 'extrap')));  sq = rad2deg(interp1(ts, s.q0(iu), tg + s.t(i1), 'linear', 'extrap'));
ha = rad2deg(wrap(interp1(th, unwrap(H.alpha(ju)), tg + H.time(j1), 'linear', 'extrap')));  hq = rad2deg(interp1(th, H.theta0(ju), tg + H.time(j1), 'linear', 'extrap'));
dAlpha = rms(ha - sa);  dArm = rms(hq - sq);  score = dAlpha + dArm;
end

function d = grid1ms(t, th0, al, V, mode)
% resample a run onto a 1 ms grid; alpha in degrees wrapped to +-180, arm in degrees
tg = (0:0.001:t(end)).';  [t, iu] = unique(t);
d.t = tg;  d.th0 = rad2deg(interp1(t, th0(iu), tg, 'linear', 'extrap'));
a = mod(interp1(t, unwrap(al(iu)), tg, 'linear', 'extrap') + pi, 2*pi) - pi;  d.alpha = rad2deg(a);
d.V = interp1(t, V(iu), tg, 'linear', 'extrap');  d.mode = interp1(t, double(mode(iu)), tg, 'previous', 'extrap');
end

function r = rowOf(c, src, t, th0, al, V, mode)
% one table row: swing-up and hold numbers of one run (bigben_metrics scores the hold; the rest comes from the supervisor mode)
t = t(:); th0 = th0(:); al = mod(al(:) + pi, 2*pi) - pi; V = V(:); mode = mode(:);
m = bigben_metrics(t, th0, al, V, mode);
capS = NaN; armCap = NaN; armSw = NaN;
i1 = find(mode == 1, 1);  i2 = find(mode == 2, 1);
if ~isempty(i1) && ~isempty(i2) && i2 > i1
    capS = t(i2) - t(i1);  armCap = rad2deg(th0(i2));  armSw = rad2deg(max(abs(th0(i1:i2))));
end
st = mode == 2;  a = find(diff([0; st]) == 1);  b = find(diff([st; 0]) == -1);
aRms = NaN;  armHold = NaN;
if ~isempty(a)
    [~, k] = max(t(b) - t(a));  ii = a(k):b(k);  armHold = rad2deg(max(abs(th0(ii))));
    jj = ii(t(ii) - t(ii(1)) > 1);  if numel(jj) > 50, aRms = rad2deg(rms(al(jj))); end
end
r = {string(c), string(src), capS, armCap, armSw, m.holdS, aRms, m.uRms, m.satPct, armHold, m.settleS, m.IAE, m.uPeak};
end
