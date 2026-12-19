function res = bigben_esp32_bridge(opts)
%BIGBEN_ESP32_BRIDGE Talk to the on-chip controller (BigBen_ESP32): listen, log, or run one trial.
% The controller (Stateflow + control laws) runs ON the ESP32. This PC script
%   - decodes the 27-byte telemetry frames (checksum checked) and logs a CSV,
%   - forwards each sample to bigben_dashboard_viewer over local UDP (digital twin = same data),
%   - with go=true runs ONE trial: waits until the chip has armed itself (encoders zeroed with the
%     pendulum hanging still), uploads parameter overrides, sends 'G' (start), lets it run for runS
%     seconds, then sends '!' (stop). '!' is also sent on Ctrl+C, on errors, and if |theta0| passes
%     abortDeg. The chip clamps every received parameter to the limits in bigben_esp32_params.
%
%   bigben_esp32_bridge(durationS=20)                   listen only (sends nothing)
%   r = bigben_esp32_bridge(go=true, runS=10, params=struct('SU_K', -80, 'HW_kickV', 5))
%   bigben_esp32_bridge(selftest=true)                  no hardware: parser + parameter-message check
%
% Frame (little endian): AA 55 | seq u16 | theta0 w0 alpha w1 Vm (single) | mode u8 | armed u8 | xor
% (xor = XOR of bytes 3..26). mode: 0 WAIT, 1 SWING-UP, 2 STABILIZATION, 3 SAFE STOP, 4 RECOVERY, 5 ARM RETURN.
% Opening the serial port resets the ESP32 (it re-zeros its encoders, motor off), so a trial starts
% from reset: the pendulum must hang still. Units: SI, alpha = 0 upright, theta0 = 0 arm centred.
arguments
    opts.port (1,1) string = "COM3"
    opts.baud (1,1) double = 921600
    opts.durationS (1,1) double = 60        % hard cap on the whole call
    opts.dashPort (1,1) double = 0          % 0 = no dashboard; 25000 = bigben_dashboard_viewer default
    opts.logFile (1,1) string = ""          % "" = Hardware/Logs/esp32_<timestamp>.csv
    opts.selftest (1,1) logical = false
    opts.go (1,1) logical = false           % true: run a trial (needs a motion build of BigBen_ESP32)
    opts.params (1,1) struct = struct()     % name -> value overrides (see bigben_esp32_params), sent before 'G'
    opts.runS (1,1) double = 10             % s of motion after 'G'
    opts.waitArmed (1,1) logical = true     % wait for the chip to arm itself; false = fixed goAfterS
    opts.goAfterS (1,1) double = 8
    opts.armTimeoutS (1,1) double = 40      % give up if the pendulum never settles
    opts.abortDeg (1,1) double = 170        % PC-side backstop: send '!' if |theta0| exceeds this
    opts.quiet (1,1) logical = false
    opts.Ts (1,1) double = 0.005            % chip step of the flashed build (0.001 for the senior-style 1 ms build)
end
Ts = opts.Ts;                                % chip step (BigBen_ESP32 build script); sets the log time axis
FRAME = 27;
T = bigben_esp32_params();

if opts.selftest
    res = selfTest(FRAME, T);
    return
end

here = fileparts(mfilename('fullpath'));
if opts.logFile == ""
    logDir = fullfile(here, '..', 'Logs');
    if ~isfolder(logDir), mkdir(logDir); end
    opts.logFile = string(fullfile(logDir, ['esp32_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS')) '.csv']));
end
fid = fopen(opts.logFile, 'w');
fprintf(fid, 'time,theta0,w0,alpha,w1,Vm,mode,armed,seq\n');
closeLog = onCleanup(@() fclose(fid)); %#ok<NASGU>

sock = []; addr = [];
if opts.dashPort > 0
    sock = java.net.DatagramSocket();
    addr = java.net.InetAddress.getByName("127.0.0.1");
    closeSock = onCleanup(@() sock.close()); %#ok<NASGU>
end

% Build the parameter messages up front so a bad name fails before anything is sent.
paramBytes = zeros(1, 0, 'uint8');
fn = fieldnames(opts.params);
for q = 1:numel(fn)
    row = find(T.name == string(fn{q}), 1);
    if isempty(row), error('bigben_esp32_bridge:BadParam', 'Unknown parameter "%s" (see bigben_esp32_params).', fn{q}); end
    v = double(opts.params.(fn{q}));
    if ~isscalar(v) || ~isfinite(v), error('bigben_esp32_bridge:BadParam', 'Parameter %s must be a finite scalar.', fn{q}); end
    if v < T.lo(row) || v > T.hi(row)
        warning('bigben_esp32_bridge:Clamp', '%s = %g is outside [%g %g]; the chip will clamp it.', fn{q}, v, T.lo(row), T.hi(row));
    end
    paramBytes = [paramBytes, paramMessage(row - 1, v)]; %#ok<AGROW>
end

if ~opts.quiet
    fprintf('Opening %s at %d baud (this resets the ESP32) ...\n', opts.port, opts.baud);
end
sp = serialport(opts.port, opts.baud);
sp.Timeout = 0.2;
flush(sp);
closeSp = onCleanup(@() stopAndClose(sp, opts.go)); %#ok<NASGU>

buf = zeros(0, 1, 'uint8');
good = 0; bad = 0; gaps = 0; lastSeq = NaN; seqBase = 0; t0 = tic; tShow = 0;
rows = zeros(0, 9);
modeNames = ["WAIT" "SWING-UP" "STABILIZATION" "SAFE STOP" "RECOVERY" "ARM RETURN"];
phase = 0; tArmed = NaN; tParamsDone = NaN; tGo = NaN; aborted = false; why = "";
mode = 0; armed = 0; v = zeros(1, 5);
if opts.go
    if ~opts.quiet
        fprintf('TRIAL: wait for arm, send %d parameter(s), GO, run %g s, STOP. Abort if |theta0| > %g deg.\n', ...
            numel(fn), opts.runS, opts.abortDeg);
    end
elseif ~opts.quiet
    fprintf('Listening for %g s. Nothing is sent to the board.\n', opts.durationS);
end
endAt = Inf;
while toc(t0) < opts.durationS && ~aborted && toc(t0) < endAt
    if opts.go
        switch phase
            case 0      % wait until the chip says it is armed (pendulum still, encoders zeroed)
                if opts.waitArmed
                    if armed == 1 && isnan(tArmed), tArmed = toc(t0); end
                    ready = ~isnan(tArmed) && toc(t0) - tArmed >= 0.3;
                else
                    ready = toc(t0) >= opts.goAfterS;
                end
                if ready
                    if ~isempty(paramBytes), writeChunked(sp, paramBytes); end
                    tParamsDone = toc(t0) + numel(paramBytes) * Ts / 0.95 + 0.15;   % chip reads one byte per step (~200 bytes/s at 5 ms)
                    phase = 1;
                elseif opts.waitArmed && toc(t0) > opts.armTimeoutS
                    why = "never armed (pendulum not still?)"; aborted = true;
                end
            case 1      % let the chip finish reading the parameter bytes, then start
                if toc(t0) >= tParamsDone
                    write(sp, uint8('G'), "uint8"); tGo = toc(t0); phase = 2;
                    endAt = tGo + opts.runS;
                    if ~opts.quiet, fprintf('>>> GO sent at t=%.1f s\n', tGo); end
                end
        end
    end
    n = sp.NumBytesAvailable;
    if n > 0
        buf = [buf; read(sp, n, "uint8")']; %#ok<AGROW>
    end
    [fr, buf, nbad] = parseFrames(buf, FRAME);
    bad = bad + nbad;
    for k = 1:size(fr, 1)
        f = fr(k, :);
        seq = double(typecast(f(3:4), 'uint16'));
        if ~isnan(lastSeq)
            d = mod(seq - lastSeq, 65536);
            if d > 1, gaps = gaps + (d - 1); end
            if seq < lastSeq, seqBase = seqBase + 65536; end
        end
        lastSeq = seq;
        v = double([typecast(f(5:8), 'single'), typecast(f(9:12), 'single'), ...
                    typecast(f(13:16), 'single'), typecast(f(17:20), 'single'), typecast(f(21:24), 'single')]);
        mode = double(f(25)); armed = double(f(26));
        t = (seqBase + seq) * Ts;
        good = good + 1;
        if opts.go && phase == 2 && abs(rad2deg(v(1))) > opts.abortDeg
            write(sp, uint8('!!!'), "uint8"); aborted = true;
            why = sprintf('|theta0| = %.0f deg > %g', rad2deg(v(1)), opts.abortDeg);
            if ~opts.quiet, fprintf('>>> ABORT: %s, stop sent\n', why); end
        end
        fprintf(fid, '%.4f,%.5f,%.5f,%.5f,%.5f,%.4f,%d,%d,%d\n', t, v(1), v(2), v(3), v(4), v(5), mode, armed, seq);
        if good <= 1e5, rows(end+1, :) = [t v mode armed seq]; end %#ok<AGROW>
        if ~isempty(sock) && k == size(fr, 1)           % newest sample of this batch only
            msg = sprintf('%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%d,%d,%d', t, v(1), v(2), v(3), v(4), v(5), mode, ...
                double(mode >= 1 && mode ~= 3), double(mode == 3));
            b = int8(msg);
            sock.send(java.net.DatagramPacket(b, numel(b), addr, opts.dashPort));
        end
    end
    if ~opts.quiet && toc(t0) - tShow >= 1 && good > 0
        tShow = toc(t0);
        fprintf('t=%6.1fs  %-13s armed=%d  theta0=%7.1f deg  alpha=%7.1f deg  Vm=%5.2f V | frames %d, bad %d, lost %d\n', ...
            toc(t0), modeNames(min(max(mode, 0), 5) + 1), armed, rad2deg(v(1)), rad2deg(v(3)), v(5), good, bad, gaps);
    end
    pause(0.002);
end
if opts.go, try, write(sp, uint8('!!!'), "uint8"); catch, end, end      % stop first, then drain the last frames
pause(0.15); n = sp.NumBytesAvailable;
if n > 0
    buf = [buf; read(sp, n, "uint8")']; %#ok<AGROW>
    [fr, ~, ~] = parseFrames(buf, FRAME);
    for k = 1:size(fr, 1)
        f = fr(k, :); seq = double(typecast(f(3:4), 'uint16'));
        vv = double([typecast(f(5:8), 'single'), typecast(f(9:12), 'single'), typecast(f(13:16), 'single'), ...
                     typecast(f(17:20), 'single'), typecast(f(21:24), 'single')]);
        tt = (seqBase + seq) * Ts;
        if isempty(rows) || tt > rows(end, 1)
            fprintf(fid, '%.4f,%.5f,%.5f,%.5f,%.5f,%.4f,%d,%d,%d\n', tt, vv(1), vv(2), vv(3), vv(4), vv(5), double(f(25)), double(f(26)), seq);
            rows(end+1, :) = [tt vv double(f(25)) double(f(26)) seq]; %#ok<AGROW>
        end
    end
end
if ~opts.quiet
    fprintf('Done. %d good frames (%.0f Hz), %d bad, %d lost. Log: %s\n', good, good / toc(t0), bad, gaps, opts.logFile);
end
res = struct('rows', rows, 'logFile', opts.logFile, 'good', good, 'bad', bad, 'lost', gaps, ...
    'aborted', aborted, 'why', why, 'metrics', trialMetrics(rows, Ts));
end

function m = trialMetrics(rows, Ts)
%TRIALMETRICS Score one trial from the log rows [t theta0 w0 alpha w1 Vm mode armed seq].
m = struct('started', false, 'captured', false, 'tCapture', NaN, 'holdMax', 0, 'holdTotal', 0, 'nCapture', 0, ...
    'armMaxDeg', NaN, 'alphaMinDeg', NaN, 'EmaxRatio', NaN, 'endMode', NaN, 'tEnd', 0);
if isempty(rows), return, end
mode = rows(:, 7); i0 = find(mode >= 1, 1);
m.endMode = mode(end);
if isempty(i0), return, end
m.started = true;
r = rows(i0:end, :); md = r(:, 7); t = r(:, 1) - r(1, 1);
m.tEnd = t(end);
m.armMaxDeg = max(abs(rad2deg(r(:, 2))));
m.alphaMinDeg = min(abs(rad2deg(r(:, 4))));
Jp = 6.4395e-05; mgl = 0.007541928; Et = 0.015083856;
m.EmaxRatio = max(0.5*Jp*r(:, 5).^2 + mgl*(1 + cos(r(:, 4)))) / Et;
on = md == 2;
if any(on)
    m.captured = true; m.tCapture = t(find(on, 1));
    d = diff([0; on; 0]); s = find(d == 1); e = find(d == -1) - 1;
    lens = (e - s + 1) * Ts;
    m.holdMax = max(lens); m.holdTotal = sum(on) * Ts; m.nCapture = numel(s);
end
end

function msg = paramMessage(idx0, value)
%PARAMMESSAGE 'S' + 2 hex digits (0-based index) + 8 hex digits (bits of the single-precision value).
bits = typecast(single(value), 'uint32');
msg = uint8(sprintf('S%02X%08X', idx0, bits));
end

function writeChunked(sp, bytes)
% The chip's receive buffer holds 256 bytes and it consumes ~200 bytes/s: send at most 120 at a time.
for i = 1:120:numel(bytes)
    write(sp, bytes(i:min(i+119, numel(bytes))), "uint8");
    if i + 119 < numel(bytes), pause(0.6); end
end
end

function stopAndClose(sp, wasGo)
% Always leave the chip stopped when we were allowed to start it.
try
    if wasGo, write(sp, uint8('!!!'), "uint8"); pause(0.05); end
catch
end
delete(sp);
end

function [frames, rest, nbad] = parseFrames(buf, FRAME)
%PARSEFRAMES Extract all complete, checksum-valid frames from a byte stream.
frames = zeros(0, FRAME, 'uint8'); nbad = 0;
while numel(buf) >= FRAME
    i = find(buf(1:end-1) == 170 & buf(2:end) == 85, 1);
    if isempty(i)
        buf = buf(end);                         % keep a possible lone 0xAA at the end
        break
    end
    if i > 1, buf = buf(i:end); end
    if numel(buf) < FRAME, break, end
    f = buf(1:FRAME)';
    c = uint8(0);
    for j = 3:26, c = bitxor(c, f(j)); end
    if c == f(27)
        frames(end+1, :) = f; %#ok<AGROW>
        buf = buf(FRAME+1:end);
    else
        nbad = nbad + 1;
        buf = buf(2:end);                       % false sync: skip one byte and re-sync
    end
end
rest = buf;
end

function ok = selfTest(FRAME, T)
% Build frames exactly like the on-chip Pack block, cut them into odd-sized pieces with
% garbage in between and one corrupted frame, and check that the parser recovers all good ones.
rng(1);
stream = zeros(0, 1, 'uint8'); want = [];
for s = 1:50
    vals = single([0.1*s, -0.2*s, pi - 0.01*s, 0.3*s, -0.05*s]);
    f = zeros(FRAME, 1, 'uint8'); f(1) = 170; f(2) = 85;
    f(3:4) = typecast(uint16(s), 'uint8');
    for q = 1:5, f(5+4*(q-1):8+4*(q-1)) = typecast(vals(q), 'uint8'); end
    f(25) = uint8(mod(s, 5)); f(26) = uint8(1);
    c = uint8(0); for j = 3:26, c = bitxor(c, f(j)); end
    f(27) = c;
    if s == 25, f(10) = bitxor(f(10), uint8(255)); else, want(end+1) = s; end %#ok<AGROW>
    junk = uint8(randi(255, randi(5), 1)); junk(junk == 170) = 1;
    stream = [stream; junk; f]; %#ok<AGROW>
end
got = []; buf = zeros(0, 1, 'uint8'); nbadTotal = 0; p = 1;
while p <= numel(stream)
    q = min(numel(stream), p + randi(40) - 1);
    buf = [buf; stream(p:q)]; p = q + 1; %#ok<AGROW>
    [fr, buf, nb] = parseFrames(buf, FRAME);
    nbadTotal = nbadTotal + nb;
    for k = 1:size(fr, 1), got(end+1) = double(typecast(fr(k, 3:4), 'uint16')); end %#ok<AGROW>
end
m = paramMessage(31, -1.5);            % parameter message round trip: 'S' + 2 hex + 8 hex
okMsg = numel(m) == 11 && m(1) == uint8('S') && hex2dec(char(m(2:3))) == 31 && ...
    typecast(uint32(hex2dec(char(m(4:11)))), 'single') == single(-1.5) && height(T) == 32 && ...
    all(T.index == (1:32)') && all(T.lo <= T.default) && all(T.default <= T.hi);
ok = isequal(got, want) && nbadTotal >= 1 && okMsg;
fprintf('Self-test: %d/%d good frames recovered, corrupt frame rejected (bad count %d): %s\n', ...
    numel(got), numel(want), nbadTotal, ifelse(ok, 'PASS', 'FAIL'));
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
