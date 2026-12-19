function BigBenDashboard()
%BIGBENDASHBOARD Real-time dashboard with the embedded 3-D digital twin, controller selection and start/stop.
%   start_bigben dashboard        (or BigBenDashboard after start_bigben)
% ONE window: connect to the ESP32, pick LQR / pole placement / PID, press START. The chip runs the whole
% controller (swing-up -> capture -> balance, Stateflow supervisor) on board; this window uploads the chosen
% gains, starts and stops the run, plots theta1 (pendulum), theta0 (arm), the motor voltage u and the active
% hybrid state, and moves the 3-D twin with the SAME measured theta0 and theta1 that the chip uses.
% REPLAY plays a logged run (Hardware/Logs/*.csv) through the same twin and plots (demo video, no hardware).
%
% Safety: the 12 V rocker switch is the e-stop. STOP latches the chip off. A run also stops by itself at
% the run time, and if |theta0| passes 170 deg (the chip's own soft limit is 145 deg, hard limit 175 deg).
% Units: angles in degrees on screen (alpha = theta1: 0 upright, +-180 hanging; theta0 = 0 arm centred).
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
if evalin('base', 'exist(''chipParams'', ''var'')') == 0
    D = design_controllers(print=false);  chip = D.chip;  K = D.K;
else
    chip = evalin('base', 'chipParams');  K = evalin('base', 'chipK');
end
names = ["LQR" "Pole placement" "PID"];  keys = ["lqr" "pp" "pid"];
fig = uifigure('Name', 'BigBen: real-time dashboard and digital twin', 'Position', [40 40 1500 860], 'Color', [0.10 0.11 0.13]);
S.fig = fig;  S.link = [];  S.state = "idle";  S.replay = [];  S.run = struct('rows', zeros(0, 9));
S.buf = zeros(0, 4);                        % [t alpha theta0 u]
S.modeNames = ["WAIT" "SWING-UP" "STABILIZATION" "SAFE STOP" "RECOVERY" "ARM RETURN"];
S.lampColor = [0.55 0.55 0.55; 0.98 0.70 0.25; 0.30 0.80 0.40; 0.90 0.30 0.30; 0.45 0.65 0.95; 0.80 0.55 0.95];

g = uigridlayout(fig, [3 3]);  g.RowHeight = {44, '1x', 70};  g.ColumnWidth = {290, '1x', 520};
g.BackgroundColor = fig.Color;  g.Padding = [8 8 8 8];

%% Top: hybrid-state lamps
lampPanel = uigridlayout(g, [1 7]);  lampPanel.Layout.Row = 1;  lampPanel.Layout.Column = [1 3];
lampPanel.BackgroundColor = fig.Color;  lampPanel.Padding = [0 0 0 0];
S.lamp = gobjects(1, 6);
for k = 1:6
    S.lamp(k) = uilabel(lampPanel, 'Text', S.modeNames(k), 'HorizontalAlignment', 'center', 'FontWeight', 'bold', ...
        'FontSize', 14, 'BackgroundColor', [0.25 0.26 0.28], 'FontColor', [0.8 0.8 0.8]);
end
S.title = uilabel(lampPanel, 'Text', 'BigBen  Furuta pendulum', 'FontSize', 15, 'FontWeight', 'bold', 'FontColor', [1 1 1], 'HorizontalAlignment', 'right');

%% Left: controls
cp = uigridlayout(g, [14 1]);  cp.Layout.Row = 2;  cp.Layout.Column = 1;  cp.RowHeight = repmat({30}, 1, 14);
cp.RowHeight{9} = 110;  cp.BackgroundColor = [0.16 0.17 0.19];
uilabel(cp, 'Text', 'ESP32 serial port', 'FontColor', [1 1 1]);
S.port = uieditfield(cp, 'text', 'Value', 'COM3');
S.btnConnect = uibutton(cp, 'Text', 'Connect (resets the chip)', 'ButtonPushedFcn', @(~, ~) onConnect());
S.status = uilabel(cp, 'Text', 'not connected', 'FontColor', [1 0.8 0.3], 'WordWrap', 'on');
uilabel(cp, 'Text', 'Balance controller', 'FontColor', [1 1 1]);
S.ctrl = uidropdown(cp, 'Items', cellstr(names), 'ItemsData', cellstr(keys), 'Value', 'lqr', 'ValueChangedFcn', @(~, ~) showGains());
uilabel(cp, 'Text', 'Run time (s, max 30)', 'FontColor', [1 1 1]);
S.runS = uispinner(cp, 'Limits', [5 30], 'Value', 30, 'Step', 5);
S.gains = uitextarea(cp, 'Editable', 'off', 'FontName', 'Consolas', 'FontSize', 11);
S.btnStart = uibutton(cp, 'Text', 'START (swing-up, then balance)', 'BackgroundColor', [0.20 0.65 0.30], 'FontWeight', 'bold', ...
    'FontSize', 14, 'Enable', 'off', 'ButtonPushedFcn', @(~, ~) onStart());
S.btnStop = uibutton(cp, 'Text', 'STOP', 'BackgroundColor', [0.85 0.15 0.15], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
    'FontSize', 18, 'ButtonPushedFcn', @(~, ~) onStop());
S.btnReplay = uibutton(cp, 'Text', 'Replay a logged run...', 'ButtonPushedFcn', @(~, ~) onReplay());
S.logLabel = uilabel(cp, 'Text', 'log: -', 'FontColor', [0.8 0.8 0.8], 'WordWrap', 'on');
S.hint = uilabel(cp, 'Text', 'Keep a hand on the 12 V switch. Esc also stops.', 'FontColor', [1 0.6 0.4], 'WordWrap', 'on');

%% Centre: 3-D digital twin
S.ax3 = uiaxes(g);  S.ax3.Layout.Row = 2;  S.ax3.Layout.Column = 2;
buildTwin(S.ax3, root);

%% Right: live plots
rp = uigridlayout(g, [3 1]);  rp.Layout.Row = 2;  rp.Layout.Column = 3;  rp.BackgroundColor = fig.Color;  rp.Padding = [0 0 0 0];
S.axA = livePlot(rp, 'theta1 pendulum (deg)', [-185 185]);
S.axT = livePlot(rp, 'theta0 arm (deg)', [-180 180]);
S.axU = livePlot(rp, 'motor voltage u (V)', [-11 11]);
S.lnA = line(S.axA, nan, nan, 'Color', [0.35 0.8 1], 'LineWidth', 1.2);
S.lnT = line(S.axT, nan, nan, 'Color', [1 0.75 0.3], 'LineWidth', 1.2);
S.lnU = line(S.axU, nan, nan, 'Color', [0.5 1 0.5], 'LineWidth', 1.2);
xlabel(S.axU, 'time (s)', 'Color', [0.8 0.8 0.8]);

%% Bottom: metrics strip
S.metrics = uilabel(g, 'Text', 'metrics appear here', 'FontSize', 15, 'FontName', 'Consolas', 'FontColor', [0.9 0.95 1], ...
    'BackgroundColor', [0.16 0.17 0.19]);
S.metrics.Layout.Row = 3;  S.metrics.Layout.Column = [1 3];

showGains();
S.timer = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.04, 'BusyMode', 'drop', 'TimerFcn', @(~, ~) tick());
fig.CloseRequestFcn = @(~, ~) onClose();
fig.WindowKeyPressFcn = @onKey;
S.lastDraw = tic;  S.lastRow = zeros(1, 9);  S.busy = false;
start(S.timer);

%% ---- callbacks ----
    function showGains()
        k = S.ctrl.Value;  kk = K.(k);
        S.gains.Value = {sprintf('%s gains (volts)', names(strcmp(keys, k))); sprintf('K1 theta0   %9.3f', kk(1)); sprintf('K2 dtheta0  %9.3f', kk(2)); ...
            sprintf('K3 theta1   %9.3f', kk(3)); sprintf('K4 dtheta1  %9.3f', kk(4)); sprintf('K5 integral %9.3f', kk(5)); 'Vm = -(K1 th0 + K2 w0 + K3 al + K4 w1 + K5 z)'};
    end

    function onConnect()
        try
            if ~isempty(S.link), delete(S.link); S.link = []; end
            S.link = bigben_link(string(S.port.Value));
            S.state = "listening";  S.status.Text = 'connected; waiting for the chip to arm (pendulum hanging still)';
        catch ME
            S.status.Text = ['cannot open port: ' ME.message];
        end
    end

    function onStart()
        if isempty(S.link) || S.busy, return, end
        S.busy = true;  cleanup = onCleanup(@() setBusy(false));
        S.btnStart.Enable = 'off';
        try
            if S.link.started || isempty(S.link.sp)             % the chip is latched after a run: reset it first
                S.status.Text = 'resetting the chip (a few seconds)...';  S.btnConnect.Enable = 'off';  drawnow;
                S.link.reset();
            end
        catch ME
            S.status.Text = ['could not reset the chip: ' ME.message ' (press Connect)'];  S.state = "listening";
            S.btnConnect.Enable = 'on';  return
        end
        S.btnConnect.Enable = 'on';
        S.state = "waitArm";  S.buf = zeros(0, 4);  S.run = struct('rows', zeros(0, 9), 'tWait', tic);
        S.status.Text = 'chip reset; waiting for it to arm (arm centred, pendulum hanging STILL)';
    end

    function setBusy(v)
        S.busy = v;
    end

    function onStop()
        % The very first thing: tell the chip to stop (latching: motor off, arm braked). Sent twice in case a byte is lost.
        if ~isempty(S.link), S.link.stop(); S.link.stop(); end
        S.replay = [];
        if S.state == "running", finishRun('stopped by user'); else, S.state = "listening"; S.status.Text = 'stopped'; end
    end

    function onKey(~, ev)
        if strcmp(ev.Key, 'escape'), onStop(); end         % Esc = STOP, also while the mouse is elsewhere
    end

    function onReplay()
        [f, p] = uigetfile(fullfile(root, 'Hardware', 'Logs', '*.csv'), 'Choose a logged run');
        if isequal(f, 0), return, end
        M = readmatrix(fullfile(p, f), 'NumHeaderLines', 1);     % time,theta0,w0,alpha,w1,Vm,mode,armed,seq
        S.replay = struct('M', M, 'i', 1, 't0', tic);  S.buf = zeros(0, 4);  S.run = struct('rows', zeros(0, 9));  S.state = "replay";
        S.logLabel.Text = ['replay: ' f];  S.status.Text = 'replaying a log through the twin';
    end

    function onClose()
        try, stop(S.timer); delete(S.timer); catch, end
        try, delete(S.link); catch, end
        delete(fig);
    end

%% ---- main loop (25 Hz) ----
    function tick()
        if ~isvalid(fig) || S.busy, return, end
        try
            rows = zeros(0, 9);
            if S.state == "replay" && ~isempty(S.replay)
                n = min(size(S.replay.M, 1), S.replay.i + max(1, round(toc(S.replay.t0)*1000)) - 1);
                rows = S.replay.M(S.replay.i:n, :);  S.replay.i = n + 1;  S.replay.t0 = tic;
                if n >= size(S.replay.M, 1), S.state = "listening"; S.status.Text = 'replay finished'; end
            elseif ~isempty(S.link) && ~isempty(S.link.sp)
                rows = S.link.poll();
            end
            if ~isempty(rows), consume(rows); end
            if ~isempty(S.link) && ~isempty(S.link.sp), runMachine(); end
        catch ME
            % Never let the display loop die, and never leave a motor running after an error.
            if S.state == "running" && ~isempty(S.link), S.link.stop(); S.link.stop(); S.state = "listening"; end
            S.status.Text = ['internal error, run stopped: ' ME.message];
            S.btnStart.Enable = 'on';
        end
    end

    function runMachine()
        L = S.link;
        switch S.state
            case "listening"
                % START is available whenever the chip is armed, and also after a run (onStart then resets the chip first)
                S.btnStart.Enable = onoff(L.last.armed == 1 || L.started);
                if startsWith(S.status.Text, 'connected'), S.status.Text = sprintf('connected, armed = %d', L.last.armed); end
            case "waitArm"
                if L.last.armed == 1
                    if ~isfield(S.run, 'tArm'), S.run.tArm = tic; end
                    if toc(S.run.tArm) > 0.4
                        L.startLog(fullfile(root, 'Hardware', 'Logs', ['esp32_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS')) '_' S.ctrl.Value '.csv']));  S.logLabel.Text = ['log: ' char(extractAfter(L.logFile, filesep + "Logs" + filesep))];
                        L.setParams(chip.(S.ctrl.Value));  pause(0.1);
                        if S.state ~= "waitArm", return, end          % STOP was pressed while the parameters were being sent: do not start
                        L.go();  S.run.tGo = tic;  S.run.rows = zeros(0, 9);  S.state = "running";
                        S.status.Text = sprintf('RUNNING %s', upper(S.ctrl.Value));
                    end
                else
                    if ~isfield(S.run, 'tWait'), S.run.tWait = tic; end
                    el = toc(S.run.tWait);
                    S.status.Text = sprintf('waiting for the chip to arm (%.0f s): hold the arm centred, let the pendulum hang STILL', el);
                    if el > 60, S.state = "listening"; S.status.Text = 'the chip did not arm within 60 s: let the pendulum hang still, then press START again'; end
                end
            case "running"
                el = toc(S.run.tGo);
                if abs(rad2deg(L.last.theta0)) > 170, L.stop(); finishRun('arm past 170 deg'); return, end
                if L.last.mode == 3, L.stop(); finishRun('chip SAFE STOP'); return, end
                if el >= S.runS.Value, L.stop(); finishRun('run time reached'); return, end
        end
    end

    function finishRun(why)
        S.state = "listening";  S.status.Text = ['run ended: ' why];
        if ~isempty(S.link), S.link.stopLog(); end
        r = S.run.rows;
        if size(r, 1) > 100
            m = bigben_metrics(r(:,1), r(:,2), r(:,4), r(:,6), r(:,7));
            S.metrics.Text = sprintf('%s | hold %.1f s (%d capture%s) | settle %.2f s | IAE %.3f | peak u %.1f V, rms %.2f V | sat %.0f%% | arm ss %.1f deg', ...
                upper(S.ctrl.Value), m.holdS, m.nCapture, repmat('s', 1, m.nCapture ~= 1), m.settleS, m.IAE, m.uPeak, m.uRms, m.satPct, m.ssArmDeg);
        end
    end

    function consume(rows)
        % Cheap part, every tick: keep the data. Only a run (or replay) is recorded for the metrics.
        if S.state == "running" || S.state == "replay", S.run.rows = [S.run.rows; rows]; end
        S.buf = [S.buf; rows(:, 1), rad2deg(wrapToPi_(rows(:, 4))), rad2deg(rows(:, 2)), rows(:, 6)];
        tEnd = S.buf(end, 1);
        S.buf = S.buf(S.buf(:,1) >= tEnd - 10, :);
        S.lastRow = rows(end, :);
        % Expensive part (graphics): at most about 12 times a second, so the buttons always stay responsive.
        if toc(S.lastDraw) < 0.08, return, end
        S.lastDraw = tic;
        draw();
    end

    function draw()
        rows = S.lastRow;  md = rows(end, 7);  tEnd = S.buf(end, 1);
        d = max(1, floor(size(S.buf, 1) / 600));  b = S.buf(1:d:end, :);
        set(S.lnA, 'XData', b(:,1), 'YData', b(:,2));  set(S.lnT, 'XData', b(:,1), 'YData', b(:,3));  set(S.lnU, 'XData', b(:,1), 'YData', b(:,4));
        for ax = [S.axA S.axT S.axU], xlim(ax, [tEnd - 10, tEnd + 0.2]); end
        setPose(S.ax3, rows(end, 2), rows(end, 4));
        for k = 1:6
            on = (k - 1) == md;
            S.lamp(k).BackgroundColor = ifelse(on, S.lampColor(k, :), [0.25 0.26 0.28]);
            S.lamp(k).FontColor = ifelse(on, [0 0 0], [0.8 0.8 0.8]);
        end
        if S.state == "running" || S.state == "replay"
            r = S.run.rows;  w = r(:,1) >= r(end,1) - 2;
            hold = 0;  if md == 2, hold = find(r(:,7) ~= 2, 1, 'last'); if isempty(hold), hold = r(end,1) - r(1,1); else, hold = r(end,1) - r(hold,1); end, end
            S.metrics.Text = sprintf('%s | state %s | hold %.1f s | theta1 rms (2 s) %.2f deg | arm %.0f deg | u %.1f V (peak %.1f)', ...
                ifelse(S.state == "replay", 'REPLAY', upper(S.ctrl.Value)), S.modeNames(md + 1), hold, rad2deg(rms(wrapToPi_(r(w,4)))), rad2deg(r(end,2)), r(end,6), max(abs(r(:,6))));
        end

    end
end

%% ---- helpers ----
function ax = livePlot(parent, ylab, yl)
ax = uiaxes(parent);  ax.Color = [0.07 0.08 0.10];  ax.XColor = [0.8 0.8 0.8];  ax.YColor = [0.8 0.8 0.8];
ax.GridColor = [0.5 0.5 0.5];  ax.YLim = yl;  grid(ax, 'on');  ylabel(ax, ylab, 'Color', [0.9 0.9 0.9]);  ax.Toolbar.Visible = 'off';
end

function buildTwin(ax, root)   % colours are those of the Simscape model's visual properties
%BUILDTWIN 3-D twin from the URDF meshes (Direct_Base / Direct_Arm / Pendulum_Link) and its joint frames.
ax.Color = [0.07 0.08 0.10];  ax.XColor = 'none';  ax.YColor = 'none';  ax.ZColor = 'none';  ax.Toolbar.Visible = 'off';
hold(ax, 'on');  axis(ax, 'equal');  view(ax, [-38 18]);
ax.XLim = [-0.14 0.14];  ax.YLim = [-0.14 0.14];  ax.ZLim = [0 0.33];
mesh = fullfile(root, 'URDF', 'BigBen', 'meshes');
gArm = hgtransform(ax);  gPF = hgtransform('Parent', gArm);  gPR = hgtransform('Parent', gPF);
addMesh(ax, fullfile(mesh, 'Direct_Base.STL'), [], [0.8824 0.8157 0.4784], 40000);
addMesh(ax, fullfile(mesh, 'Direct_Arm.STL'), gArm, [0.2510 0.4235 0.7490], 60000);
addMesh(ax, fullfile(mesh, 'Pendulum_Link.STL'), gPR, [0.8196 0.8392 0.8392], 2000);
armJoint = makehgtform('translate', [0 0.037 0.1815]);                       % URDF Joint_Arm origin, axis -Z
pendFrame = makehgtform('translate', [0 -0.024752688 0.069]) * makehgtform('zrotate', pi) * makehgtform('xrotate', -pi/2);   % Joint_Pendulum, axis +Z
set(gPF, 'Matrix', pendFrame);
set(gArm, 'Matrix', armJoint);
camlight(ax, 'headlight');  fill = camlight(ax, 'left');  fill.Color = [0.35 0.38 0.45];  lighting(ax, 'gouraud');
% floor with a grid, so the model does not float
[gx, gy] = meshgrid(-0.14:0.02:0.14);  surface(ax, gx, gy, -0.002*ones(size(gx)), 'FaceColor', [0.10 0.11 0.13], 'EdgeColor', [0.22 0.24 0.28], 'FaceLighting', 'none');
camzoom(ax, 1.25);
ax.UserData = struct('gArm', gArm, 'gPR', gPR, 'armJoint', armJoint);
title(ax, 'Digital twin (driven by the measured theta0 and theta1)', 'Color', [0.9 0.9 0.9]);
end

function addMesh(ax, file, parent, color, nFaces)
% The reduced mesh is cached in the temp folder (reducing the 143 000-face arm takes several seconds).
[~, nm] = fileparts(file);
cache = fullfile(tempdir, sprintf('bigben_twin_%s_%d.mat', nm, nFaces));
if isfile(cache)
    fv = load(cache).fv;
else
    tr = stlread(file);
    fv = struct('faces', tr.ConnectivityList, 'vertices', tr.Points);
    if size(fv.faces, 1) > nFaces, fv = reducepatch(fv, nFaces / size(fv.faces, 1)); end
    save(cache, 'fv');
end
if isempty(parent), parent = ax; end
patch('Parent', parent, 'Faces', fv.faces, 'Vertices', fv.vertices, 'FaceColor', color, 'EdgeColor', 'none', ...
    'FaceLighting', 'gouraud', 'AmbientStrength', 0.25, 'DiffuseStrength', 0.75, 'SpecularStrength', 0.35, 'SpecularExponent', 12);
end

function setPose(ax, theta0, alpha)
u = ax.UserData;
set(u.gArm, 'Matrix', u.armJoint * makehgtform('zrotate', -theta0));     % Joint_Arm axis is -Z
set(u.gPR, 'Matrix', makehgtform('zrotate', alpha));                     % Joint_Pendulum axis is +Z, alpha = 0 upright
end

function a = wrapToPi_(a)
a = mod(a + pi, 2*pi) - pi;
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end

function s = onoff(c)
if c, s = 'on'; else, s = 'off'; end
end
