function T = compare_sim_hardware(logs)
%COMPARE_SIM_HARDWARE Simulation versus experiment for the three controllers (rubric: "simulation vs experiment").
%   T = compare_sim_hardware(logs)
%
% logs is a struct with, per controller, the hardware log (a file name in Hardware/Logs) of the run to show:
%     logs = struct('LQR', 'esp32_..._.csv', 'PP', 'esp32_..._.csv', 'PID', 'esp32_..._.csv');
% A controller that is left out is skipped. Without an argument the choice stored in Hardware/Logs/evidence.mat
% is used (a struct `logs` saved there).
%
% For each controller the script
%   1. scores the hardware log with bigben_metrics.m (the same function that scores the simulation),
%   2. takes the simulated swing-up run from Results/simulation/traces.mat (run start_bigben results first),
%   3. aligns both at the capture instant (the start of the longest STABILIZATION hold), and
%   4. writes Results/sim_vs_hw/sim_vs_hw_metrics.csv and one overlay figure per controller.
% The swing-up uses the same supervisor parameters on the chip and in the simulation (Control/design_swingup.m),
% but the hardware has friction, quantisation and a voltage dead zone that the model does not, so the two are
% compared at the level of behaviour (capture, hold, effort), not sample by sample.
arguments
    logs (1,1) struct = struct()
end
root = fileparts(fileparts(mfilename('fullpath')));
if isempty(fieldnames(logs))
    ev = fullfile(root, 'Hardware', 'Logs', 'evidence.mat');
    assert(isfile(ev), 'Pass a struct of log names, e.g. struct(''LQR'', ''esp32_....csv'').');
    logs = load(ev).logs;
end
simFile = fullfile(root, 'Results', 'simulation', 'traces.mat');
assert(isfile(simFile), 'Run start_bigben results first (it writes Results/simulation/traces.mat).');
S = load(simFile).traces;
outDir = fullfile(root, 'Results', 'sim_vs_hw');
if ~isfolder(outDir), mkdir(outDir); end

rows = {};
for c = string(fieldnames(logs)).'
    H = readtable(fullfile(root, 'Hardware', 'Logs', logs.(c)));
    mh = bigben_metrics(H.time, H.theta0, H.alpha, H.Vm, H.mode);
    s = S.(sprintf('%s_4', c));                                 % simulated swing-up run (test 4)
    ms = bigben_metrics(s.t, s.q0, s.alpha, s.V, s.mode);
    for src = ["simulation" "hardware"]
        if src == "simulation", m = ms; else, m = mh; end
        rows(end+1, :) = {c, src, m.nCapture, m.holdS, m.settleS, m.ssAlphaDeg, m.ssArmDeg, m.IAE, m.ITAE, ...
            m.uPeak, m.uRms, m.satPct}; %#ok<AGROW>
    end

    % overlay, time zero = start of the longest hold in each source
    f = figure('Visible', 'off', 'Position', [100 100 900 650]);
    tl = tiledlayout(f, 3, 1);
    title(tl, sprintf('%s: simulation vs hardware, aligned at the capture of the longest hold', c));
    sh = holdStart(H.time, H.mode);  ss = holdStart(s.t, s.mode);
    sig = {rad2deg(mod(H.alpha + pi, 2*pi) - pi), rad2deg(H.theta0), H.Vm; rad2deg(s.alpha), rad2deg(s.q0), s.V};
    lab = {'pendulum alpha (deg)', 'arm theta0 (deg)', 'motor voltage (V)'};
    for r = 1:3
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
        plot(ax, s.t - ss, sig{2,r}, 'LineWidth', 1.2);
        plot(ax, H.time - sh, sig{1,r}, 'LineWidth', 1.2);
        ylabel(ax, lab{r}); xlim(ax, [-3 15]);
        if r == 1, legend(ax, {'simulation', 'hardware'}, 'Location', 'northeast'); ylim(ax, [-30 30]); end
    end
    xlabel(ax, 'time since capture (s)');
    exportgraphics(f, fullfile(outDir, sprintf('%s_sim_vs_hw.png', c)), 'Resolution', 150);
    close(f);
end
T = cell2table(rows, 'VariableNames', {'controller', 'source', 'captures', 'hold_s', 'settle_s', ...
    'ssAlpha_deg', 'ssArm_deg', 'IAE', 'ITAE', 'uPeak_V', 'uRms_V', 'sat_pct'});
writetable(T, fullfile(outDir, 'sim_vs_hw_metrics.csv'));
disp(T);
end

function t0 = holdStart(t, mode)
% time at which the longest uninterrupted STABILIZATION (mode 2) stretch begins; 0 if there is none
isStab = mode == 2;
a = find(diff([0; isStab(:)]) == 1);  b = find(diff([isStab(:); 0]) == -1);
if isempty(a), t0 = 0; return, end
[~, k] = max(t(b) - t(a));
t0 = t(a(k));
end
