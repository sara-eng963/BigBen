classdef bigben_link < handle
%BIGBEN_LINK Serial link to the on-chip controller (BigBen_ESP32): telemetry in, commands out.
% The controller (Stateflow + control laws) runs ON the ESP32. This class only
%   - decodes the 27-byte telemetry frames (checksum checked) and logs them to a CSV,
%   - uploads parameter overrides ('S' messages, clamped by the chip to the limits of bigben_esp32_params),
%   - sends 'G' (start) and '!' (stop, latched on the chip).
% It is shared by the dashboard (BigBenDashboard) and the scripted test runner (bigben_run_test).
%
% Frame (little endian): AA 55 | seq u16 | theta0 w0 alpha w1 Vm (single) | mode u8 | armed u8 | xor
% (xor = XOR of bytes 3..26). mode: 0 WAIT, 1 SWING-UP, 2 STABILIZATION, 3 SAFE STOP, 4 RECOVERY, 5 ARM RETURN.
% Opening the serial port RESETS the ESP32 (it re-zeros its encoders with the motor off), so every trial
% starts from a reset with the pendulum hanging still. Units: SI, alpha = 0 upright, theta0 = 0 arm centred.
%
%   L = bigben_link("COM3");  L.poll();  L.setParams(struct('HW_K3', -30));  L.go();  L.stop();  delete(L)
    properties (SetAccess = private)
        port string
        baud double = 921600
        Ts double = 0.001               % chip step: sets the time axis of the log
        sp                              % serialport object
        buf = zeros(0, 1, 'uint8')
        last = struct('t', 0, 'theta0', 0, 'w0', 0, 'alpha', 0, 'w1', 0, 'u', 0, 'mode', 0, 'armed', 0)
        good double = 0                 % valid frames, bad frames, frames lost (sequence gaps)
        bad double = 0
        lost double = 0
        logFile string = ""
        started logical = false         % true once 'G' was sent on this connection
    end
    properties (Access = private)
        fid double = -1
        lastSeq double = NaN
        seqBase double = 0
        params table
    end
    properties (Constant)
        FRAME = 27
        MODE_NAMES = ["WAIT" "SWING-UP" "STABILIZATION" "SAFE STOP" "RECOVERY" "ARM RETURN"]
    end

    methods
        function obj = bigben_link(port, opts)
            arguments
                port (1,1) string = "COM3"
                opts.baud (1,1) double = 921600
                opts.Ts (1,1) double = 0.001
            end
            obj.port = port;  obj.baud = opts.baud;  obj.Ts = opts.Ts;
            obj.params = bigben_esp32_params();
            obj.open();
        end

        function open(obj)
            %OPEN Open the port (this resets the ESP32) and clear the decoder state.
            obj.closePort();
            % Windows can need a moment before a just-closed COM port can be opened again: retry for about 3 s.
            lastErr = [];
            for attempt = 1:6
                try
                    obj.sp = serialport(obj.port, obj.baud);
                    lastErr = [];
                    break
                catch lastErr
                    pause(0.5);
                end
            end
            if ~isempty(lastErr), obj.sp = []; rethrow(lastErr); end
            obj.sp.Timeout = 0.2;
            flush(obj.sp);
            obj.buf = zeros(0, 1, 'uint8');
            obj.lastSeq = NaN;  obj.seqBase = 0;
            obj.good = 0;  obj.bad = 0;  obj.lost = 0;  obj.started = false;
            obj.last.armed = 0;  obj.last.mode = 0;
        end

        function reset(obj)
            %RESET Re-open the port: the chip restarts, re-zeros its encoders and waits to be armed.
            obj.stopLog();
            obj.open();
        end

        function rows = poll(obj)
            %POLL Read what arrived. Returns rows [t theta0 w0 alpha w1 u mode armed seq] (also logged).
            rows = zeros(0, 9);
            if isempty(obj.sp), return, end
            n = obj.sp.NumBytesAvailable;
            if n > 0
                obj.buf = [obj.buf; read(obj.sp, n, "uint8")'];
            end
            [fr, obj.buf, nbad] = bigben_link.parseFrames(obj.buf, obj.FRAME);
            obj.bad = obj.bad + nbad;
            rows = zeros(size(fr, 1), 9);
            for k = 1:size(fr, 1)
                f = fr(k, :);
                seq = double(typecast(f(3:4), 'uint16'));
                if ~isnan(obj.lastSeq)
                    d = mod(seq - obj.lastSeq, 65536);
                    if d > 1, obj.lost = obj.lost + (d - 1); end
                    if seq < obj.lastSeq, obj.seqBase = obj.seqBase + 65536; end
                end
                obj.lastSeq = seq;
                v = double([typecast(f(5:8), 'single'), typecast(f(9:12), 'single'), typecast(f(13:16), 'single'), ...
                            typecast(f(17:20), 'single'), typecast(f(21:24), 'single')]);
                t = (obj.seqBase + seq) * obj.Ts;
                rows(k, :) = [t v double(f(25)) double(f(26)) seq];
                obj.good = obj.good + 1;
                if obj.fid > 0
                    fprintf(obj.fid, '%.4f,%.5f,%.5f,%.5f,%.5f,%.4f,%d,%d,%d\n', t, v, double(f(25)), double(f(26)), seq);
                end
            end
            if ~isempty(rows)
                r = rows(end, :);
                obj.last = struct('t', r(1), 'theta0', r(2), 'w0', r(3), 'alpha', r(4), 'w1', r(5), 'u', r(6), 'mode', r(7), 'armed', r(8));
            end
        end

        function setParams(obj, p)
            %SETPARAMS Upload parameter overrides (struct name -> value). Call after the chip is armed, before go().
            names = fieldnames(p);
            msg = zeros(1, 0, 'uint8');
            for q = 1:numel(names)
                row = find(obj.params.name == string(names{q}), 1);
                if isempty(row), error('bigben_link:BadParam', 'Unknown parameter "%s" (see bigben_esp32_params).', names{q}); end
                v = double(p.(names{q}));
                if ~isscalar(v) || ~isfinite(v), error('bigben_link:BadParam', 'Parameter %s must be a finite scalar.', names{q}); end
                if v < obj.params.lo(row) || v > obj.params.hi(row)
                    warning('bigben_link:Clamp', '%s = %g is outside [%g %g]; the chip will clamp it.', names{q}, v, obj.params.lo(row), obj.params.hi(row));
                end
                msg = [msg, bigben_link.paramMessage(row - 1, v)]; %#ok<AGROW>
            end
            % The chip's receive buffer holds 256 bytes: send at most 120 at a time, then let it read them.
            for i = 1:120:numel(msg)
                write(obj.sp, msg(i:min(i+119, numel(msg))), "uint8");
                pause(max(0.15, min(120, numel(msg) - i + 1) * obj.Ts / 0.95 + 0.15));
                obj.poll();
            end
        end

        function go(obj)
            %GO Start the run. The chip only starts when it is armed and the build has motion enabled.
            write(obj.sp, uint8('G'), "uint8");
            obj.started = true;
        end

        function stop(obj)
            %STOP Latching stop on the chip (motor off, arm braked). A new run needs reset().
            try, write(obj.sp, uint8('!!!'), "uint8"); catch, end
        end

        function startLog(obj, file)
            %STARTLOG Log every received frame to CSV (default Hardware/Logs/esp32_<time>.csv).
            arguments
                obj
                file (1,1) string = ""
            end
            obj.stopLog();
            if file == ""
                logDir = fullfile(fileparts(mfilename('fullpath')), '..', 'Logs');
                if ~isfolder(logDir), mkdir(logDir); end
                file = string(fullfile(logDir, ['esp32_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS')) '.csv']));
            end
            obj.fid = fopen(file, 'w');
            fprintf(obj.fid, 'time,theta0,w0,alpha,w1,Vm,mode,armed,seq\n');
            obj.logFile = file;
        end

        function stopLog(obj)
            if obj.fid > 0, fclose(obj.fid); obj.fid = -1; end
        end

        function delete(obj)
            obj.stopLog();
            obj.closePort();
        end
    end

    methods (Access = private)
        function closePort(obj)
            if ~isempty(obj.sp)
                if obj.started, try, write(obj.sp, uint8('!!!'), "uint8"); pause(0.05); catch, end, end
                try, delete(obj.sp); catch, end
                obj.sp = [];
            end
        end
    end

    methods (Static)
        function msg = paramMessage(idx0, value)
            %PARAMMESSAGE 'S' + 2 hex digits (0-based index) + 8 hex digits (bits of the single-precision value).
            bits = typecast(single(value), 'uint32');
            msg = uint8(sprintf('S%02X%08X', idx0, bits));
        end

        function [frames, rest, nbad] = parseFrames(buf, FRAME)
            %PARSEFRAMES Extract all complete, checksum-valid frames from a byte stream.
            frames = zeros(0, FRAME, 'uint8'); nbad = 0;
            while numel(buf) >= FRAME
                i = find(buf(1:end-1) == 170 & buf(2:end) == 85, 1);
                if isempty(i)
                    buf = buf(end);                     % keep a possible lone 0xAA at the end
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
                    buf = buf(2:end);                   % false sync: skip one byte and re-sync
                end
            end
            rest = buf;
        end

        function ok = selftest()
            %SELFTEST No hardware: frames cut into odd pieces with junk and one corrupt frame must be recovered.
            rng(1);
            FRAME = bigben_link.FRAME;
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
                [fr, buf, nb] = bigben_link.parseFrames(buf, FRAME);
                nbadTotal = nbadTotal + nb;
                for k = 1:size(fr, 1), got(end+1) = double(typecast(fr(k, 3:4), 'uint16')); end %#ok<AGROW>
            end
            T = bigben_esp32_params();
            m = bigben_link.paramMessage(31, -1.5);
            okMsg = numel(m) == 11 && m(1) == uint8('S') && hex2dec(char(m(2:3))) == 31 && ...
                typecast(uint32(hex2dec(char(m(4:11)))), 'single') == single(-1.5) && ...
                all(T.index == (1:height(T))') && all(T.lo <= T.default) && all(T.default <= T.hi);
            ok = isequal(got, want) && nbadTotal >= 1 && okMsg;
            fprintf('bigben_link self-test: %d/%d good frames recovered, corrupt frame rejected (bad %d), parameter message %s: %s\n', ...
                numel(got), numel(want), nbadTotal, string(okMsg), string(ok));
        end
    end
end
