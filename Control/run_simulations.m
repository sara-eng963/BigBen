function T = run_simulations(opts)
%RUN_SIMULATIONS Simulate PID, pole placement and LQR on BigBen_Hybrid and tabulate the metrics (Project Description 4.7).
%   T = run_simulations()               runs everything, writes Results/simulation/
%   T = run_simulations(quick=true)     shorter runs (smoke test)
%
% Same model, solver, stop time and voltage limit (10 V) for all three controllers. Tests per controller:
%   release +5 deg and -5 deg   balance only (selector 1/2/3), arm 0, rates 0: transient metrics
%   release 10 deg              the standard disturbance test (a 10 deg push): peak deviation and recovery time
%   swing-up from hanging (180 deg)  selector 6, the Stateflow supervisor swings up, captures and balances (20 s)
% Metrics come from bigben_metrics.m, the same function that scores the hardware logs.
% Output: Results/simulation/metrics.csv and figures (PNG). Run start_bigben first (or let this call it).
arguments
    opts.quick (1,1) logical = false
end
root = fileparts(fileparts(mfilename('fullpath')));
if evalin('base', 'exist(''K_lqr_sim'', ''var'')') == 0, start_bigben; end
outDir = fullfile(root, 'Results', 'simulation');
if ~isfolder(outDir), mkdir(outDir); end
mdl = 'BigBen_Hybrid';
load_system(mdl);
ctrl = ["PID" "PP" "LQR"];                                  % selector 1, 2, 3
tBal = ifelse(opts.quick, 3, 8);  tSwing = ifelse(opts.quick, 8, 20);
rows = {};  traces = struct();
for c = 1:3
    assignin('base', 'SU_stabController', c);
    tests = {sprintf('release +5 deg'), 5, tBal, c; 'release -5 deg', -5, tBal, c; ...
             'disturbance 10 deg', 10, tBal, c; 'swing-up from hanging (180 deg)', 180, tSwing, 6};
    for k = 1:size(tests, 1)
        in = Simulink.SimulationInput(mdl);
        in = in.setVariable('bigBenReleaseDeg', tests{k,2});
        in = in.setBlockParameter([mdl '/Controller'], 'Value', num2str(tests{k,4}));
        in = in.setModelParameter('StopTime', num2str(tests{k,3}), 'ReturnWorkspaceOutputs', 'on');
        out = sim(in);
        L = out.logsout;
        t = L.get('q1').Values.Time;
        q1 = L.get('q1').Values.Data;  q0 = interp1(L.get('q0').Values.Time, L.get('q0').Values.Data, t);
        V = interp1(L.get('V').Values.Time, L.get('V').Values.Data, t);
        mode = interp1(L.get('mode').Values.Time, double(L.get('mode').Values.Data), t, 'previous', 'extrap');
        alpha = mod(q1 + pi, 2*pi) - pi;
        if tests{k,4} <= 3, mode = 2*ones(size(t)); end      % balance-only runs: the whole run is the hold
        if tests{k,2} == 10, td = 0; else, td = NaN; end
        m = bigben_metrics(t, q0, alpha, V, mode, tDist = td);
        rows(end+1, :) = {ctrl(c), tests{k,1}, m.tCapture, m.holdS, m.settleS, m.riseS, m.overshootDeg, m.peakT, ...
            m.ssAlphaDeg, m.ssArmDeg, m.IAE, m.ISE, m.ITAE, m.uPeak, m.uRms, m.satPct, m.maxDevDeg, m.recoverS, ...
            rad2deg(max(abs(q0)))}; %#ok<AGROW>
        traces.(sprintf('%s_%d', ctrl(c), k)) = struct('t', t, 'alpha', alpha, 'q0', q0, 'V', V, 'mode', mode);
        fprintf('%-4s %-24s hold %5.1fs settle %5.2fs IAE %.4f peakV %.1f armMax %.0f deg\n', ctrl(c), tests{k,1}, m.holdS, m.settleS, m.IAE, m.uPeak, rad2deg(max(abs(q0))));
    end
end
T = cell2table(rows, 'VariableNames', {'controller', 'test', 'tCapture_s', 'hold_s', 'settle_s', 'rise_s', ...
    'overshoot_deg', 'peakTime_s', 'ssAlpha_deg', 'ssArm_deg', 'IAE', 'ISE', 'ITAE', 'uPeak_V', 'uRms_V', ...
    'sat_pct', 'maxDev_deg', 'recover_s', 'armMax_deg'});
writetable(T, fullfile(outDir, 'metrics.csv'));
save(fullfile(outDir, 'traces.mat'), 'traces', 'T');

% Figures: balance response to the +5 deg release, and the swing-up run, all three controllers overlaid
cols = lines(3);
f1 = figure('Visible', 'off', 'Position', [100 100 900 700]);
tl = tiledlayout(f1, 3, 1);  title(tl, 'Release +5 deg: balance response of the three controllers (simulation)');
labels = {'pendulum alpha (deg)', 'arm theta0 (deg)', 'motor voltage (V)'};  fld = {'alpha', 'q0', 'V'};  sc = [180/pi 180/pi 1];
for r = 1:3
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    for c = 1:3, s = traces.(sprintf('%s_1', ctrl(c))); plot(ax, s.t, s.(fld{r})*sc(r), 'Color', cols(c,:), 'LineWidth', 1.2); end
    ylabel(ax, labels{r});
    if r == 1, legend(ax, cellstr(ctrl), 'Location', 'northeast'); end
end
xlabel(ax, 'time (s)');
exportgraphics(f1, fullfile(outDir, 'release_5deg.png'), 'Resolution', 150);
f2 = figure('Visible', 'off', 'Position', [100 100 900 700]);
tl = tiledlayout(f2, 3, 1);  title(tl, 'Swing-up from hanging and balance, supervised by the Stateflow chart (simulation)');
for r = 1:3
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    for c = 1:3, s = traces.(sprintf('%s_4', ctrl(c))); plot(ax, s.t, s.(fld{r})*sc(r), 'Color', cols(c,:), 'LineWidth', 1.2); end
    ylabel(ax, labels{r});
    if r == 1, legend(ax, cellstr(ctrl), 'Location', 'northeast'); end
end
xlabel(ax, 'time (s)');
exportgraphics(f2, fullfile(outDir, 'swing_up.png'), 'Resolution', 150);
close([f1 f2]);
fprintf('Wrote %s\n', fullfile(outDir, 'metrics.csv'));
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
