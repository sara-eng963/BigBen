function out = bigben_hw_pulse(volts, port)
%BIGBEN_HW_PULSE One short open-loop voltage pulse, logged to Hardware/Logs.
% 0.1 s baseline, 0.4 s pulse, then coast (identification-test timing).
% Start with the arm centred and the pendulum hanging still, 12 V ON, hand on
% the switch. The ESP32 watchdog stops the motor if this script stops sending.
arguments
    volts (1,1) double {mustBeFinite, mustBeInRange(volts,-3,3)} = 3
    port  (1,1) string = "COM3"
end
cfg = bigben_hw_config();
tBase = 0.1; tDrive = 0.4; tCoast = 1.5;        % s
armAbort = deg2rad(90);                          % script-side abort

sp = serialport(port, cfg.baud, "Timeout", 0.5);
configureTerminator(sp, "LF");
closer = onCleanup(@() stopAndClose(sp)); %#ok<NASGU>
pause(2); flush(sp);                             % port opening resets the ESP32

disp("Port open, motor DISABLED. Arm centred, pendulum hanging still, area clear?");
input("Turn the 12 V switch ON, keep a hand on it, then press Enter to fire the pulse: ", "s");
flush(sp);

writeline(sp, "E1");
rows = zeros(0,5); t0 = []; status = "complete"; waited = 0; tEnd = tBase + tDrive + tCoast;
while true
    line = readline(sp);
    if ~isstring(line) || ismissing(line) || strlength(line) == 0, status = "telemetry timeout"; break, end
    if ~startsWith(line,"T,"), continue, end
    v = sscanf(char(line), "T,%f,%f,%f,%f,%f,%f,%f,%f,%f");
    if numel(v) ~= 9, continue, end
    tUs = v(2); arm = v(3); pend = v(4); appliedV = v(5); en = v(6); flt = v(7);
    if flt ~= 0, status = "firmware fault " + flt; break, end
    if isempty(t0)
        waited = waited + 1;
        if en ~= 1
            if waited > 100, status = "enable rejected"; break, end
            continue
        end
        t0 = tUs;
    end
    t = (tUs - t0)*1e-6;
    x = bigben_hw_angles(arm, pend, cfg);
    if abs(x(1)) > armAbort, status = "arm abort"; break, end
    u = volts * (t >= tBase && t < tBase + tDrive);
    writeline(sp, sprintf("U%.3f", u));
    rows(end+1,:) = [t, u, appliedV, x(1), x(2) - pi]; %#ok<AGROW>
    if t >= tEnd, break, end
end
writeline(sp, "E0");

if size(rows,1) < 3, out = struct("data",[],"status",status); disp("No data: " + status); return, end
dt = diff(rows(:,1));
T = table(rows(:,1), rows(:,2), rows(:,4), [0; diff(rows(:,4))./dt], ...
          rows(:,5), [0; diff(rows(:,5))./dt], ...
          VariableNames = ["time","input","arm_position","arm_velocity","pendulum_position","pendulum_velocity"]);
logDir = fullfile(fileparts(mfilename("fullpath")), "..", "Logs");
if ~isfolder(logDir), mkdir(logDir); end
file = fullfile(logDir, sprintf("pulse_%+.1fV_%s.csv", volts, string(datetime("now","Format","yyyyMMdd_HHmmss"))));
writetable(T, file);
iEnd = find(T.time >= tBase + tDrive, 1);
fprintf("status: %s | samples %d | max |arm| %.1f deg | arm at drive end %.1f deg | pendulum swing +/-%.1f deg\n", ...
    status, height(T), rad2deg(max(abs(T.arm_position))), rad2deg(T.arm_position(iEnd)), ...
    rad2deg((max(T.pendulum_position)-min(T.pendulum_position))/2));
fprintf("saved %s\n", file);
out = struct("data", T, "status", status);
end

function stopAndClose(sp)
try, writeline(sp,"E0"); writeline(sp,"E0"); catch, end
delete(sp)
end
