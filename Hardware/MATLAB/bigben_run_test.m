function M = bigben_run_test(controller, nRuns, opts)
%BIGBEN_RUN_TEST Scripted repeat runs of one controller on the real rig (repeat tests for the metrics table).
%   M = bigben_run_test("LQR", 6)        % "LQR", "PP" or "PID"; 6 runs of 30 s
%
% Each run: reset the chip, wait for it to arm, upload the gains of Control/design_controllers.m (exactly, no
% hand edits), start, record to Hardware/Logs/esp32_*.csv, stop at the run time. Between runs the chip is
% reset again, so the pendulum must hang still (give it a few seconds; the batch waits 3 s).
% Same code path as the dashboard (bigben_esp32_bridge -> bigben_link protocol); this is the version the
% batches in Hardware/Logs/README.md were taken with.
%
% SAFETY: hand on the 12 V rocker switch for the whole batch. The chip clamps every parameter, limits the motor
% to 10 V, returns the arm at 145 deg, latches SAFE STOP at 175 deg; this function also stops the batch if the
% arm passes 170 deg when the chip is not already in SAFE STOP, and after more than 4 aborts.
% Create the file <tempdir>/bigben_stop.txt to end the batch after the current run.
%
% Output M: one row per run [captures hold_s settle_s ssAlpha_deg ssArm_deg uPeak_V sat_pct].
arguments
    controller (1,1) string {mustBeMember(controller, ["LQR", "PP", "PID"])}
    nRuns (1,1) double {mustBeInteger, mustBePositive} = 6
    opts.runS (1,1) double = 29.5
end
here = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(here));
addpath(here, fullfile(root, 'Control'), fullfile(root, 'Modeling', 'Analytical (lagrangian)'));
D = design_controllers(print=false);
P = D.chip.(lower(controller));
fprintf('%s batch: %d runs, K = %s\n', controller, nRuns, mat2str(D.K.(lower(controller))(1:5), 4));
stopFile = fullfile(tempdir, 'bigben_stop.txt');
if isfile(stopFile), delete(stopFile); end
M = nan(nRuns, 7);  nAbort = 0;
for k = 1:nRuns
    if isfile(stopFile), fprintf('stop file found, finishing\n'); break, end
    fprintf('%s run %d/%d\n', controller, k, nRuns);
    r = bigben_esp32_bridge(go=true, runS=opts.runS, params=P, quiet=true, durationS=100, armTimeoutS=45, Ts=0.001);
    if r.aborted && contains(r.why, 'never armed'), pause(8);     % one retry if the chip did not arm
        r = bigben_esp32_bridge(go=true, runS=opts.runS, params=P, quiet=true, durationS=100, armTimeoutS=45, Ts=0.001);
    end
    rows = r.rows;
    if r.aborted
        nAbort = nAbort + 1;
        inSafe = ~isempty(rows) && rows(end,7) == 3 && contains(r.why, 'theta0');   % chip already stopped itself
        fprintf('  ABORT: %s (chip in SAFE STOP: %d)\n', r.why, inSafe);
        if ~(inSafe && nAbort <= 4), fprintf('stopping the batch\n'); break, end
    end
    if size(rows, 1) > 100
        m = bigben_metrics(rows(:,1), rows(:,2), rows(:,4), rows(:,6), rows(:,7));
        M(k, :) = [m.nCapture m.holdS m.settleS m.ssAlphaDeg m.ssArmDeg m.uPeak m.satPct];
        fprintf('  captures %d, hold %.1f s, alpha ss %.1f deg, arm ss %.1f deg, peak u %.1f V, sat %.0f%%  %s\n', ...
            m.nCapture, m.holdS, m.ssAlphaDeg, m.ssArmDeg, m.uPeak, m.satPct, r.logFile);
    end
    pause(3);
end
end
