function R = bigben_hil_tune(configs, opts)
%BIGBEN_HIL_TUNE Run a list of hand-catch hardware trials back to back and score them.
% configs: struct array with fields controller, gainScale, fricScale, vdead, vmax
% Instructions are written to a status file (tempdir/bigben_status.txt) that a
% separate console window displays live: get ready, GO (lift and let go), trial over.
% The motor power may stay on: the model never drives the motor until the pendulum
% is within 15 deg of upright. Safety: vmax <= 12 V, arm soft limit 100 deg, ESP32
% watchdog, and a person watching. Score = longest continuous stabilisation (s).
arguments
    configs struct
    opts.repeats (1,1) double = 2
    opts.gapS (1,1) double = 10
    opts.stopTime (1,1) double = 8
    opts.port (1,1) string = "COM3"
    opts.dashPort (1,1) double = 0     % >0: stream to bigben_dashboard_viewer(port)
end
for c = configs(:)'
    assert(c.vmax <= 12, 'vmax above 12 V (the supply) is not allowed.');
end
statusFile = fullfile(tempdir, 'bigben_status.txt');    % shown live in a separate window
say = @(varargin) writeStatus(statusFile, varargin{:});
setappdata(0, 'BigBenCue', @() say('>>>>>>  GO!  LIFT THE PENDULUM TO UPRIGHT AND LET GO  <<<<<<', ...
    'You have about 8 seconds.'));                       % called by the System block
cleanup = onCleanup(@() setappdata(0, 'BigBenCue', [])); %#ok<NASGU>
R = table();
trial = 0; total = numel(configs) * opts.repeats;
for k = 1:numel(configs)
    c = configs(k);
    for rep = 1:opts.repeats
        trial = trial + 1;
        fprintf('\n--- Trial %d/%d: %s x%.2f fric %.2f vdead %.2f vmax %.1f ---\n', ...
            trial, total, c.controller, c.gainScale, c.fricScale, c.vdead, c.vmax);
        isSwing = isfield(c, 'swing') && c.swing;
        if isSwing
            setappdata(0, 'BigBenCue', @() say('>>>>>>  GO!  HANDS OFF - SWING-UP RUNNING  <<<<<<', 'Stay clear. Switch OFF if the arm swings hard.'));
        else
            setappdata(0, 'BigBenCue', @() say('>>>>>>  GO!  LIFT THE PENDULUM TO UPRIGHT AND LET GO  <<<<<<', 'You have about 8 seconds.'));
        end
        hdr = sprintf('TRIAL %d of %d   (%s x%.2f, fric %.2f, vdead %.2f, vmax %.1f)', trial, total, ...
            c.controller, c.gainScale, c.fricScale, c.vdead, c.vmax);
        for sec = opts.gapS:-1:1
            say(hdr, sprintf('GET READY: centre the arm, hold the pendulum HANGING STILL.  Start in %d s', sec));
            pause(1);
        end
        say(hdr, 'Starting... keep the pendulum hanging still for 2 more seconds.');
        logFile = "";
        try
            logFile = string(bigben_hil_run(c.controller, port=opts.port, enable=true, ...
                gainScale=c.gainScale, fricScale=c.fricScale, vdead=c.vdead, vmax=c.vmax, ...
                stopTime=opts.stopTime, dashboard=false, dashPort=opts.dashPort, gains=getfield_default(c, 'K'), ...
                swingUp=isSwing, su=optField(c, 'su', struct()), kickV=optField(c, 'kickV', 4), ...
                armSoftDeg=optField(c, 'armSoftDeg', 100), capW0=optField(c, 'capW0', 3), brake=optField(c, 'brake', 4), capArmDeg=optField(c, 'capArmDeg', 45), capBand=optField(c, 'capBand', 0), vmaxStab=optField(c, 'vmaxStab', NaN), bemf=logical(optField(c, 'bemf', false))));
        catch err
            say('BATCH ABORTED: trial failed (check ESP32 USB and 12 V).');
            error('bigben_hil_tune:TrialFailed', ...
                'Trial %d failed, batch aborted (check the ESP32 USB and 12 V): %s', trial, err.message);
        end
        say(hdr, 'TRIAL OVER. Catch the pendulum, centre the arm, stay clear.');
        s = scoreLog(logFile);
        armAbort = optField(c, 'armAbortDeg', optField(c, 'armSoftDeg', 100) + 20);   % default: soft limit + 20 deg (coasting after a stop)
        if s.armMax >= armAbort
            say(sprintf('BATCH ABORTED: arm went past %.0f deg.', armAbort));
            error('bigben_hil_tune:ArmRunaway', 'Trial %d: arm reached %.0f deg (>= %.0f). Batch stopped for safety.', trial, s.armMax, armAbort);
        end
        row = table(trial, string(c.controller), string(tagOf(c)), c.gainScale, c.fricScale, c.vdead, c.vmax, ...
            s.longest, s.total, s.nAttempts, s.armRange, s.satFrac, s.armMax, s.tCap, logFile, ...
            'VariableNames', {'trial','controller','tag','gainScale','fricScale','vdead','vmax', ...
            'longestHold_s','totalStab_s','attempts','armRange_deg','satFrac','armMax_deg','tCapture_s','log'});
        R = [R; row]; %#ok<AGROW>
        fprintf('RESULT: longest hold %.2f s | total %.2f s | attempts %d | arm range in hold %.0f deg | arm max (whole run) %.0f deg | first capture %.2f s | saturated %.0f%%\n', ...
            s.longest, s.total, s.nAttempts, s.armRange, s.armMax, s.tCap, 100 * s.satFrac);
    end
end
say('ALL TRIALS DONE. Thank you - you can relax.');
fprintf('\n===== SUMMARY =====\n');
G = groupsummary(R, ["tag","gainScale","fricScale","vdead","vmax"], ...
    ["mean","max"], "longestHold_s");
disp(G);
folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'Logs');
writetable(R, fullfile(folder, "tune_" + string(datetime("now","Format","yyyyMMdd_HHmmss")) + ".csv"));
end

function s = scoreLog(logFile)
s = struct('longest', 0, 'total', 0, 'nAttempts', 0, 'armRange', NaN, 'satFrac', NaN, 'armMax', NaN, 'tCap', NaN);
if strlength(logFile) == 0 || ~isfile(logFile), return, end
T = readtable(logFile);
s.armMax = max(abs(rad2deg(T.theta0)));
m = T.mode == 2;
if any(m), s.tCap = T.time(find(m, 1)); end
if ~any(m), return, end
dt = median(diff(T.time));
d = diff([0; m; 0]);
st = find(d == 1); en = find(d == -1) - 1;
len = (en - st + 1) * dt;
% ignore 1-2 sample blips
keep = len >= 0.1;
st = st(keep); en = en(keep); len = len(keep);
if isempty(len), return, end
[s.longest, i] = max(len);
s.total = sum(len); s.nAttempts = numel(len);
th = rad2deg(T.theta0(st(i):en(i)));
s.armRange = max(th) - min(th);
s.satFrac = mean(abs(T.u(st(i):en(i))) > 2.99);
end

function writeStatus(file, varargin)
txt = strjoin(string(varargin), newline);
fid = fopen(file, 'w'); fprintf(fid, '%s\n', txt); fclose(fid);
fprintf('%s\n', txt);
end

function k = getfield_default(c, name)
if isfield(c, name), k = c.(name); else, k = []; end
end

function t = tagOf(c)
if isfield(c, 'tag'), t = c.tag; else, t = c.controller; end
end

function v = optField(c, name, default)
if isfield(c, name), v = c.(name); else, v = default; end
end
