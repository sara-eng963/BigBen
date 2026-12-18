function bigben_hw_monitor(port, durationS)
%BIGBEN_HW_MONITOR Read-only live monitor of the ESP32 telemetry.
% Sends NO commands, so the motor stays disabled. Close the Arduino Serial
% Monitor first (only one program can hold the port). Opening the port resets
% the ESP32 and zeroes the counts: start with the arm centred and the pendulum
% hanging still.
arguments
    port (1,1) string = "COM3"
    durationS (1,1) double = 60
end
cfg = bigben_hw_config();
sp = serialport(port, cfg.baud, "Timeout", 1);
configureTerminator(sp, "LF");
closer = onCleanup(@() delete(sp)); %#ok<NASGU>
pause(2); flush(sp);   % skip the boot text after the reset

fig = figure("Name","BigBen hardware monitor (read-only)");
tl = tiledlayout(fig,3,1);
ax0 = nexttile(tl); h0 = animatedline(ax0,"MaximumNumPoints",2000);
ylabel(ax0,"\theta_0 (deg)"); grid(ax0,"on")
ax1 = nexttile(tl); h1 = animatedline(ax1,"MaximumNumPoints",2000);
ylabel(ax1,"\theta_1 (deg, 0 = upright)"); grid(ax1,"on")
ax2 = nexttile(tl); h2 = animatedline(ax2,"MaximumNumPoints",2000);
ylabel(ax2,"\omega_1 (rad/s)"); xlabel(ax2,"time (s)"); grid(ax2,"on")

prev = []; w0 = 0; w1 = 0; lost = 0; n = 0; tStart = tic;
while toc(tStart) < durationS && isvalid(fig)
    line = readline(sp);
    if isempty(line) || ~startsWith(line,"T,"), continue, end
    % T,seq,t_us,armCounts,pendCounts,appliedV,enabled,fault,invArm,invPend
    v = sscanf(char(line), "T,%f,%f,%f,%f,%f,%f,%f,%f,%f");
    if numel(v) ~= 9, continue, end
    seq = v(1); tUs = v(2); arm = v(3); pend = v(4);
    en = v(6); flt = v(7); invA = v(8); invP = v(9);
    x = bigben_hw_angles(arm, pend, cfg);
    if ~isempty(prev)
        lost = lost + (seq - prev.seq - 1);
        dt = (tUs - prev.tUs)*1e-6;
        a = dt/(cfg.velTau + dt);
        w0 = w0 + a*((x(1)-prev.x(1))/dt - w0);
        w1 = w1 + a*((x(2)-prev.x(2))/dt - w1);
    end
    prev = struct("seq",seq,"tUs",tUs,"x",x);
    t = tUs*1e-6; n = n + 1;
    addpoints(h0, t, rad2deg(x(1)));
    addpoints(h1, t, rad2deg(atan2(sin(x(2)),cos(x(2)))));
    addpoints(h2, t, w1);
    if mod(n,10) == 0
        title(tl, sprintf("arm %d | pend %d | lost %d | invalid %d/%d | en %d fault %d | w0 %.2f w1 %.2f rad/s", ...
            arm,pend,lost,invA,invP,en,flt,w0,w1));
        drawnow limitrate
    end
end
end
