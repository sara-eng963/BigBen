function bigben_hw_turncheck(port)
%BIGBEN_HW_TURNCHECK Measure the pendulum encoder's counts per revolution (read-only).
% Sends NO commands, so the motor stays disabled. Hang the pendulum still, run this,
% follow the on-screen steps: turn the pendulum ONE full circle in one direction,
% slowly, and stop where you started. The script reports the counts it travelled.
arguments
    port (1,1) string = "COM3"
end
cfg = bigben_hw_config();
sp = serialport(port, cfg.baud, "Timeout", 1);
configureTerminator(sp, "LF");
closer = onCleanup(@() delete(sp)); %#ok<NASGU>
fprintf('\n=== PENDULUM ENCODER CHECK (read-only, motor stays off) ===\n');
fprintf('Step 1: hold the pendulum HANGING STILL. Connecting...\n');
pause(2); flush(sp);
for s = 5:-1:1
    fprintf('   starting in %d ...\n', s); pause(1);
end
flush(sp);
% reference count at the hanging position
p0 = NaN;
while isnan(p0)
    l = readline(sp);
    if ~ismissing(l) && startsWith(l, "T,")
        v = sscanf(char(l), "T,%f,%f,%f,%f");
        if numel(v) >= 4, p0 = v(4); end
    end
end
fprintf('\n>>>>>>  GO: turn the pendulum ONE FULL CIRCLE, slowly, one direction only  <<<<<<\n');
fprintf('        (up over the top and round to hanging again; then stop and let go)\n\n');
t0 = tic; pMin = p0; pMax = p0; p = p0; lastMove = tic; lastPrint = p0; moved = false;
while toc(t0) < 60
    l = readline(sp);
    if ismissing(l) || ~startsWith(l, "T,"), continue, end
    v = sscanf(char(l), "T,%f,%f,%f,%f");
    if numel(v) < 4, continue, end
    pNew = v(4);
    if pNew ~= p, lastMove = tic; end
    p = pNew; pMin = min(pMin, p); pMax = max(pMax, p);
    if abs(p - lastPrint) >= 150
        fprintf('   moved so far: %d counts  (%.0f deg if 2400/rev, %.0f deg if 800/rev)\n', ...
            p - p0, (p - p0) * 360 / 2400, (p - p0) * 360 / 800);
        lastPrint = p;
    end
    if max(abs(pMax - p0), abs(pMin - p0)) > 300, moved = true; end
    if moved && toc(lastMove) > 3, break, end        % stopped for 3 s after moving
end
net = p - p0; span = pMax - pMin;
fprintf('\n=== RESULT ===\n');
fprintf('start %d | end %d | net travel %d counts | min %d | max %d | span %d\n', p0, p, net, pMin, pMax, span);
if abs(net) > 1500 && abs(net) < 3300
    fprintf('One full circle = %d counts, close to 2400 -> the code value (600 PPR x4) is right.\n', abs(net));
elseif abs(net) > 600 && abs(net) < 1000
    fprintf('One full circle = %d counts, close to 800 -> the encoder is 200 PPR x4, NOT 2400. Tell the team.\n', abs(net));
else
    fprintf('Net travel %d counts is not close to 800 or 2400: it was probably not one clean circle in one direction. Run it again.\n', abs(net));
end
end
