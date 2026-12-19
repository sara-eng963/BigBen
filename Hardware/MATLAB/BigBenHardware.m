classdef BigBenHardware < matlab.System
%BIGBENHARDWARE Simulink block: serial link to the ESP32 I/O firmware.
% Inputs : u    motor command in volts (equivalent PWM voltage, as in the logger)
%          mode 1 swing-up, 2 stabilization, 3 safe stop (logging/dashboard only)
% Output : y = [theta0; w0; alpha; w1; fault; enabled; t]
%   theta0  arm angle (rad), zero = arm position at power-up
%   w0      arm rate (rad/s), differenced and low-passed (cfg.velTau)
%   alpha   pendulum angle from upright, wrapped to +/-pi (rad), 0 = upright
%   w1      pendulum rate (rad/s)
%   fault   firmware fault code (0 none, 1 watchdog, 2 arm limit, 3 stop)
%   enabled firmware motor-enable flag (0/1)
%   t       seconds since the first packet (hardware clock)
% The blocking serial read paces the model at the firmware's 200 Hz telemetry.
% Dry run (Enable = false): the controller runs and is logged, but the motor is
% never enabled. Every run saves Hardware/Logs/hil_<time>.csv on termination.

    properties (Nontunable)
        ComPort = 3          % serial port number: 3 means COM3
        Enable = false       % false = dry run, motor never enabled
        SimMode = false      % software test only: no serial port, fixed fake measurement
        SimTheta0 = 0        % SimMode arm angle (rad)
        SimTheta1 = pi       % SimMode pendulum angle, model coordinates (pi = hanging)
        DrawEvery = 20       % in-loop dashboard refresh every N steps (0 = off; stalls the loop)
        DashPort = 0         % >0: stream every sample over local UDP to bigben_dashboard_viewer
        Ts = 0.005           % s, must equal the firmware telemetry period
    end

    properties (Access = private)
        sp = []
        udp = []
        udpAddr = []
        cfg
        fresh = false
        meas = zeros(7,1)
        lastApplied = 0
        prevSeq = NaN
        prevT = NaN
        prevX = [0; 0]
        w = [0; 0]
        t0 = NaN
        skipped = 0
        stepCount = 0
        logData = zeros(0,11)
        logN = 0
        sentDisable = false
        stopCount = 0
        enableSent = false
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.cfg = bigben_hw_config();
            if obj.DashPort > 0, obj.udp = java.net.DatagramSocket(); obj.udpAddr = java.net.InetAddress.getByName("127.0.0.1"); end
            obj.logData = zeros(24000, 11);
            obj.logN = 0; obj.fresh = false; obj.prevSeq = NaN; obj.prevT = NaN;
            obj.prevX = [0; 0]; obj.w = [0; 0]; obj.t0 = NaN; obj.skipped = 0;
            obj.stepCount = 0; obj.stopCount = 0; obj.sentDisable = false; obj.enableSent = false;
            if ~obj.SimMode
                obj.sp = serialport("COM" + string(obj.ComPort), obj.cfg.baud, "Timeout", 0.5);
                configureTerminator(obj.sp, "LF");
                pause(2); flush(obj.sp);          % opening the port resets the ESP32
                cueFcn = getappdata(0, 'BigBenCue');   % optional "GO" message (bigben_hil_tune)
                if isa(cueFcn, 'function_handle'), cueFcn(); end
                % E1 is sent in the first step, right before the first U: the model
                % initialisation takes longer than the firmware's 50 ms watchdog.
            end
        end

        function y = outputImpl(obj, varargin)
            if ~obj.fresh
                readSample(obj);
                obj.fresh = true;
            end
            y = obj.meas;
        end

        function updateImpl(obj, u, mode)
            y = obj.meas;
            if ~isfinite(u), u = 0; end
            if ~obj.SimMode
                if obj.Enable && ~obj.enableSent && y(5) == 0 && mode ~= 3
                    writeline(obj.sp, "E1");      % enable and feed the watchdog in one go
                    obj.enableSent = true;
                end
                writeline(obj.sp, sprintf("U%.3f", u));
                if mode == 3 && ~obj.sentDisable      % safe stop: drop the enable once the arm has slowed
                    obj.stopCount = obj.stopCount + 1;   % (the chart brakes meanwhile); never wait more than 1.5 s
                    if abs(y(2)) < 0.5 || obj.stopCount > 150
                        writeline(obj.sp, "E0");
                        obj.sentDisable = true;
                    end
                end
            end
            obj.stepCount = obj.stepCount + 1;
            obj.logN = obj.logN + 1;
            if obj.logN > size(obj.logData, 1)
                obj.logData(end + 12000, 11) = 0;
            end
            obj.logData(obj.logN, :) = [y(7), y(1), y(2), y(3), y(4), u, ...
                obj.lastApplied, mode, y(6), y(5), obj.skipped];
            live = struct('t', y(7), 'theta0', y(1), 'w0', y(2), 'alpha', y(3), ...
                'w1', y(4), 'u', u, 'mode', mode, 'enabled', y(6), 'fault', y(5));
            setappdata(0, 'BigBenLive', live);
            if ~isempty(obj.udp)
                try
                    msg = int8(sprintf('%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%d,%d,%d', y(7), y(1), y(2), y(3), y(4), u, mode, y(6), y(5)));
                    obj.udp.send(java.net.DatagramPacket(msg, numel(msg), obj.udpAddr, int32(obj.DashPort)));
                catch
                end
            end
            if obj.DrawEvery > 0 && mod(obj.stepCount, obj.DrawEvery) == 0
                bigben_dashboard(live);
            end
            obj.fresh = false;
        end

        function releaseImpl(obj)
            if ~isempty(obj.udp), try, obj.udp.close(); catch, end, obj.udp = []; end
            if ~obj.SimMode && ~isempty(obj.sp)
                try, writeline(obj.sp, "U0"); writeline(obj.sp, "E0"); writeline(obj.sp, "E0"); catch, end
                try, delete(obj.sp); catch, end
                obj.sp = [];
            end
            if ~obj.SimMode && obj.logN > 2
                d = obj.logData(1:obj.logN, :);
                T = array2table(d, "VariableNames", {'time','theta0','omega0','alpha', ...
                    'omega1','u','appliedV','mode','enabled','fault','skipped'});
                folder = fullfile(fileparts(mfilename("fullpath")), "..", "Logs");
                if ~isfolder(folder), mkdir(folder); end
                file = fullfile(folder, "hil_" + string(datetime("now","Format","yyyyMMdd_HHmmss")) + ".csv");
                writetable(T, file);
                setappdata(0, 'BigBenLastLog', char(file));
            end
        end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', obj.Ts);
        end
        function n  = getNumInputsImpl(~),        n  = 2;          end
        function n  = getNumOutputsImpl(~),       n  = 1;          end
        function sz = getOutputSizeImpl(~),       sz = [7 1];      end
        function dt = getOutputDataTypeImpl(~),   dt = "double";   end
        function c  = isOutputComplexImpl(~),     c  = false;      end
        function f  = isOutputFixedSizeImpl(~),   f  = true;       end
        function [f1, f2] = isInputDirectFeedthroughImpl(~, ~, ~)
            f1 = false; f2 = false;
        end
    end

    methods (Static, Access = protected)
        function s = getSimulateUsingImpl,  s = "Interpreted execution"; end
        function f = showSimulateUsingImpl, f = false;                  end
    end

    methods (Access = private)
        function readSample(obj)
            if obj.SimMode
                seq = obj.stepCount; tUs = obj.stepCount * obj.Ts * 1e6;
                x = [obj.SimTheta0; obj.SimTheta1]; fault = 0; en = double(obj.Enable);
                applied = 0;
            else
                got = false;
                for k = 1:50
                    line = readline(obj.sp);
                    if ~isstring(line) || ismissing(line) || strlength(line) == 0
                        error("BigBenHardware:Timeout", "No telemetry from the ESP32 for 0.5 s.");
                    end
                    while obj.sp.NumBytesAvailable >= 50       % skip stale packets, keep the newest
                        l2 = readline(obj.sp);
                        if isstring(l2) && ~ismissing(l2) && startsWith(l2, "T,"), line = l2; end
                    end
                    if startsWith(line, "T,")
                        v = sscanf(char(line), "T,%f,%f,%f,%f,%f,%f,%f,%f,%f");
                        if numel(v) == 9, got = true; break, end
                    end
                end
                if ~got
                    error("BigBenHardware:BadData", "No valid telemetry line received.");
                end
                seq = v(1); tUs = v(2); applied = v(5); en = v(6); fault = v(7);
                x = bigben_hw_angles(v(3), v(4), obj.cfg);
            end
            if isnan(obj.t0), obj.t0 = tUs; end
            if ~isnan(obj.prevT)
                dt = (tUs - obj.prevT) * 1e-6;
                if dt > 0
                    a = dt / (obj.cfg.velTau + dt);
                    obj.w = obj.w + a * ((x - obj.prevX) / dt - obj.w);
                end
                obj.skipped = obj.skipped + max(0, seq - obj.prevSeq - 1);
            end
            obj.prevSeq = seq; obj.prevT = tUs; obj.prevX = x;
            alpha = atan2(sin(x(2)), cos(x(2)));
            obj.lastApplied = applied;
            obj.meas = [x(1); obj.w(1); alpha; obj.w(2); fault; en; (tUs - obj.t0) * 1e-6];
        end
    end
end
