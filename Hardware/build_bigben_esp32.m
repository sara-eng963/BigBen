function build_bigben_esp32(opts)
%BUILD_BIGBEN_ESP32 Generate Hardware/BigBen_ESP32.slx (controller runs ON the ESP32).
%
% Follows the approach of the senior project (Senior2Projects/Furuta-Pendulum):
% Simulink + Stateflow model, Embedded Coder, Simulink Support Package for Arduino
% Hardware, ESP32-WROOM target. Our own gains, limits and parameters; the swing-up
% energy law and the chart guards are the team's (SU_* values from start_bigben).
%
%   build_bigben_esp32()                  build the model only (nothing generated)
%   build_bigben_esp32(generate=true)     also generate C code (no compile, no upload)
%
% Safe by construction: HW_run = 0 (default) keeps the motor off forever; the chip
% then only sends telemetry. Set HW_run = 1 only for an approved, supervised test.
% Does not touch BigBen_HIL.slx or any team file. Refuses to overwrite.
%
% Model:  Encoder x2 -> Sensing -> Stateflow supervisor -> Drive -> PWM + 2 direction pins
%                                        \-> Pack -> Serial Transmit (telemetry to PC)
arguments
    opts.generate (1,1) logical = false
    opts.compile (1,1) logical = false     % true: generate AND compile (still no upload)
    % "plain" = the senior project's hand-off rule (|alpha|<=15 deg, |w1|<=7 rad/s) -- try this first.
    % "band"  = our extra hardware-tuned rule (|w1+10*alpha|<=4, arm speed <=1, arm angle <=60 deg).
    opts.guards (1,1) string {mustBeMember(opts.guards, ["plain", "band"])} = "plain"
    opts.run (1,1) double = 0          % HW_run: 0 = motor never enabled (telemetry only)
    opts.maxRun (1,1) double = 20      % s of motion before the chart latches SAFE_STOP
    opts.settle (1,1) double = 2       % s minimum after reset before the chip may arm
    opts.stableS (1,1) double = 1      % s the encoders must be still (within 2 counts) before zeroing/arming
    opts.tau (1,1) double = 0.015      % s velocity low-pass time constant (5 ms was tried and made capture worse)
    opts.Ts (1,1) double = 0.005       % s, fixed step on the chip (senior project used 0.001)
    opts.overwrite (1,1) logical = false
end

here = fileparts(mfilename('fullpath'));
mdl = 'BigBen_ESP32';
file = fullfile(here, [mdl '.slx']);
if isfile(file)
    if opts.overwrite, delete(file);
    else, error('build_bigben_esp32:Exists', '%s already exists. Delete it or pass overwrite=true.', file); end
end
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system('arduinolib'); load_system('arduinosensorlib');
new_system(mdl);
Ts = opts.Ts;
% Board first: block pin checks (encoder interrupt pins etc.) depend on it.
set_param(mdl, 'HardwareBoard', 'ESP32-WROOM (Arduino Compatible)');
set_param(mdl, 'SystemTargetFile', 'ert.tlc');
set_param(mdl, 'GenCodeOnly', 'on');          % default: generate C code only
% The target's default build action is "Build, load and run" = it UPLOADS to the board.
% This model is always saved with "Build" (compile only). Flashing is a separate, approved step.
codertarget.data.setParameterValue(getActiveConfigSet(mdl), 'Runtime.BuildAction', 'Build');
% The package default for the serial port used by Serial Transmit is 9600 baud, far too slow
% for the 200 Hz telemetry (a full TX buffer would block the control loop). Match the senior: 921600.
codertarget.data.setParameterValue(getActiveConfigSet(mdl), 'Serial.Serial0_baud_rate', '921600');

%% Constants (model workspace: the generated code keeps them as tunable parameters)
% Tunable parameters live in ONE vector P (32 values) inside the chip; the table (names, defaults,
% limits) is shared with the PC side in MATLAB/bigben_esp32_params.m. The PC changes values at run
% time with the S command (see Command decode below): no rebuild or re-flash to tune. The chip clamps
% every received value to [lo hi], so a wrong command cannot leave the safety envelope.
addpath(fullfile(here, 'MATLAB'));
TUN = bigben_esp32_params(guards=opts.guards, maxRun=opts.maxRun);
tunNames = cellstr(TUN.name); tunDef = TUN.default; tunLo = TUN.lo; tunHi = TUN.hi;
NP = numel(tunDef);
% Build-time constants (model workspace): the step and the master motor flag.
mws = get_param(mdl, 'ModelWorkspace');
assignin(mws, 'HW_Ts', Ts);
assignin(mws, 'HW_run', opts.run);
% Chart code refers to tunables by name; on the chip they are elements of the vector P.
tr = @(s) tunReplace(s, tunNames);

set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', num2str(Ts), 'StopTime', 'inf');

%% Encoders (arm 26/27, pendulum 34/35: same pins as the working firmware)
encA = [mdl '/Arm encoder'];  encP = [mdl '/Pendulum encoder'];
add_block('arduinosensorlib/Encoder', encA, 'Position', [40 60 120 110]);
add_block('arduinosensorlib/Encoder', encP, 'Position', [40 150 120 200]);
set_param(encA, 'InputA', '26', 'InputB', '27', 'Mode', 'No reset', 'SampleTime', num2str(Ts));
set_param(encP, 'InputA', '34', 'InputB', '35', 'Mode', 'No reset', 'SampleTime', num2str(Ts));

%% Sensing: counts -> [theta0 w0 alpha w1 armed]  (same maths as bigben_hw_angles + low-pass, opts.tau)
% Arming = zeroing: after a minimum wait, the encoders are zeroed (and the chip becomes "armed")
% once BOTH counts have stayed within 2 counts for stableS seconds, i.e. the pendulum hangs still
% and the arm is not moving. Until then the zero keeps following the counts.
sensCode = strjoin({
 'function [theta0, w0, alpha, w1, armed] = sensing(armCnt, pendCnt)'
 '%#codegen'
 sprintf('Ts = %.6g; tau = %.6g; nMin = round(%.6g/Ts); nStable = round(%.6g/Ts);', Ts, opts.tau, opts.settle, opts.stableS)
 'persistent k offA offP prev0 prev1 v0 v1 refA refP stable isArmed'
 'if isempty(k)'
 '    k = 0; offA = 0; offP = 0; prev0 = 0; prev1 = pi; v0 = 0; v1 = 0;'
 '    refA = double(armCnt); refP = double(pendCnt); stable = 0; isArmed = false;'
 'end'
 'k = k + 1;'
 'if ~isArmed'
 '    if abs(double(armCnt) - refA) <= 2 && abs(double(pendCnt) - refP) <= 2'
 '        stable = stable + 1;'
 '    else'
 '        stable = 0; refA = double(armCnt); refP = double(pendCnt);'
 '    end'
 '    offA = double(armCnt); offP = double(pendCnt);'
 '    if k >= nMin && stable >= nStable, isArmed = true; end'
 'end'
 '% The Arduino Encoder block counts in the OPPOSITE direction to our old firmware (verified'
 '% numerically on the same A/B sequence: old -8, block +8), so both signs are flipped here to'
 '% keep the convention the gains were tuned in: theta0 = +raw_old, theta1 = pi - raw_old.'
 'x0 = -(double(armCnt) - offA) * 2*pi/1500;         % arm (new motor: 1500 counts/rev)'
 'x1 = pi + (double(pendCnt) - offP) * 2*pi/2400;    % 0 = upright, hanging = +-pi'
 'if ~isArmed'
 '    v0 = 0; v1 = 0;'
 'else'
 '    a = Ts / (tau + Ts);'
 '    v0 = v0 + a * ((x0 - prev0)/Ts - v0);'
 '    v1 = v1 + a * ((x1 - prev1)/Ts - v1);'
 'end'
 'prev0 = x0; prev1 = x1;'
 'theta0 = x0; w0 = v0; w1 = v1;'
 'alpha = atan2(sin(x1), cos(x1));'
 'armed = double(isArmed);'}, newline);
sens = [mdl '/Sensing'];
add_block('simulink/User-Defined Functions/MATLAB Function', sens, 'Position', [200 90 330 190]);
setEMScript(sens, sensCode);

%% Stateflow supervisor (same logic as BigBen_HIL plus a WAIT state and a run-time limit)
sup = [mdl '/Hybrid supervisor'];
add_block('sflib/Chart', sup, 'Position', [420 80 600 200]);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.Chart', 'Path', sup);
ch.ChartUpdate = 'DISCRETE'; ch.SampleTime = num2str(Ts); ch.ActionLanguage = 'MATLAB';
for name = {'theta0', 'w0', 'alpha', 'w1', 'armed', 'go'}
    d = Stateflow.Data(ch); d.Name = name{1}; d.Scope = 'Input';
end
d = Stateflow.Data(ch); d.Name = 'P'; d.Scope = 'Input'; d.Props.Array.Size = num2str(NP);   % tunable vector
for name = {'Vm', 'mode'}
    d = Stateflow.Data(ch); d.Name = name{1}; d.Scope = 'Output';
end
d = Stateflow.Data(ch); d.Name = 'HW_Ts';  d.Scope = 'Parameter';
d = Stateflow.Data(ch); d.Name = 'HW_run'; d.Scope = 'Parameter';
d = Stateflow.Data(ch); d.Name = 'z';  d.Scope = 'Local'; d.Props.InitialValue = '0';
d = Stateflow.Data(ch); d.Name = 'tk'; d.Scope = 'Local'; d.Props.InitialValue = '0';
d = Stateflow.Data(ch); d.Name = 'ts'; d.Scope = 'Local'; d.Props.InitialValue = '0';   % steps spent in the current swing-up

nl = newline;
wait = strjoin({'WAIT', 'entry,during:', '    Vm = 0;', '    mode = 0;'}, nl);
swing = strjoin({'SWING_UP', 'entry,during:', ...
    '    tk = tk + 1;', ...
    '    ts = ts + 1;', ...
    '    if HW_swingEnable ~= 0', ...
    '        Vm = SU_K*(SU_Etarget - (0.5*SU_Jp*w1^2 + SU_mgl*(1+cos(alpha)))) * w1*cos(alpha);', ...
    '        Vm = Vm - SU_Kp_arm*theta0 - SU_Kd_arm*w0;', ...
    '        if abs(w1) < 0.15 && abs(alpha) > 2.5 && ts*HW_Ts < 0.3', ...   % one-shot start pulse (stands in for the initial disturbance)
    '            Vm = Vm + HW_kickV;', ...
    '        end', ...
    '        Vm = Vm + HW_Ke*w0;', ...
    '        Vm = Vm + HW_Vfric*min(max(w0/HW_eps0,-1),1);', ...
    '        Vm = Vm + HW_Vdead*tanh(Vm/0.5);', ...
    '    else', ...
    '        Vm = 0;', ...
    '    end', ...
    '    Vm = min(max(Vm,-HW_Vmax),HW_Vmax);', ...
    '    mode = 1;'}, nl);
stab = strjoin({'STABILIZATION', 'entry,during:', ...
    '    tk = tk + 1;', ...
    '    ts = 0;', ...
    '    if mode ~= 2', ...
    '        z = 0;', ...
    '    end', ...
    '    z = z - HW_Ts*theta0;', ...
    '    Vm = -(HW_K(1)*theta0 + HW_K(2)*w0 + HW_K(3)*alpha + HW_K(4)*w1 + HW_K(5)*z);', ...
    '    Vm = Vm + HW_Vfric*min(max(w0/HW_eps0,-1),1);', ...
    '    Vm = Vm + HW_Vdead*tanh(Vm/0.5);', ...
    '    Vm = min(max(Vm,-HW_VmaxStab),HW_VmaxStab);', ...
    '    mode = 2;'}, nl);
safe = strjoin({'SAFE_STOP', 'entry,during:', ...
    '    if abs(w0) > 0.5', ...
    '        Vm = -HW_brake*min(max(w0/1,-1),1);', ...
    '    else', ...
    '        Vm = 0;', ...
    '    end', ...
    '    mode = 3;'}, nl);

% Recovery (as in the senior project): motor off (arm braked) until the pendulum has calmed
% down and hangs low, then swing up again.
recov = strjoin({'RECOVERY', 'entry,during:', ...
    '    tk = tk + 1;', ...
    '    ts = 0;', ...
    '    if abs(w0) > 0.5', ...
    '        Vm = -HW_brake*min(max(w0/1,-1),1);', ...
    '    else', ...
    '        Vm = 0;', ...
    '    end', ...
    '    mode = 4;'}, nl);
sRC = Stateflow.State(ch); sRC.Position = [600 120 200 90]; sRC.LabelString = tr(recov);
sWT = Stateflow.State(ch); sWT.Position = [40 20 300 70];   sWT.LabelString = tr(wait);
sSU = Stateflow.State(ch); sSU.Position = [40 140 470 150]; sSU.LabelString = tr(swing);
sST = Stateflow.State(ch); sST.Position = [40 350 470 150]; sST.LabelString = tr(stab);
sSF = Stateflow.State(ch); sSF.Position = [600 230 200 90]; sSF.LabelString = tr(safe);
% ARM_RETURN: at the arm soft limit the controller does not give up. It drives the arm back toward centre
% (P+D on the arm, capped), then swing-up resumes, so the pendulum is tried again. SAFE_STOP stays for the
% hard limit, the run-time limit and the stop command.
armret = strjoin({'ARM_RETURN', 'entry,during:', ...
    '    tk = tk + 1;', ...
    '    ts = 0;', ...
    '    Vm = -(HW_recKp*theta0 + HW_recKd*w0);', ...
    '    Vm = min(max(Vm,-HW_recVmax),HW_recVmax);', ...
    '    mode = 5;'}, nl);
sAR = Stateflow.State(ch); sAR.Position = [600 340 200 110]; sAR.LabelString = tr(armret);

t0 = Stateflow.Transition(ch);
t0.Destination = sWT; t0.DestinationOClock = 0;
t0.SourceEndpoint = t0.DestinationEndpoint - [0 30];

okGuard   = 'abs(theta0) < HW_armSoft && tk*HW_Ts < HW_maxRun';
okGuard   = [okGuard ' && go ~= 0'];                        % a stop command ('!') leaves every active state
safeGuard = '[abs(theta0) >= HW_armHard || tk*HW_Ts >= HW_maxRun || go == 0]';
armGuard  = '[abs(theta0) >= HW_armSoft && abs(theta0) < HW_armHard && tk*HW_Ts < HW_maxRun && go ~= 0]';   % soft limit -> ARM_RETURN
tGo = Stateflow.Transition(ch); tGo.Source = sWT; tGo.Destination = sSU;
tGo.LabelString = tr('[armed ~= 0 && HW_run ~= 0 && go ~= 0]');   % needs the build flag AND a PC "G" command
tCapture = Stateflow.Transition(ch); tCapture.Source = sSU; tCapture.Destination = sST;
tCapture.LabelString = tr(['[abs(alpha) <= SU_captureAngle && ((HW_capBand <= 0 && abs(w1) <= SU_captureSpeed) || (HW_capBand > 0 && abs(w1 + 10*alpha) <= HW_capBand)) && abs(w0) <= HW_capW0 && abs(theta0) <= HW_capArm && ' okGuard ']']);
tExit = Stateflow.Transition(ch); tExit.Source = sST; tExit.Destination = sSU;
tExit.LabelString = tr(['[abs(alpha) >= SU_exitAngle && ' okGuard ']']);
tSafe1 = Stateflow.Transition(ch); tSafe1.Source = sSU; tSafe1.Destination = sSF; tSafe1.LabelString = tr(safeGuard);
tSafe2 = Stateflow.Transition(ch); tSafe2.Source = sST; tSafe2.Destination = sSF; tSafe2.LabelString = tr(safeGuard);
tRec = Stateflow.Transition(ch); tRec.Source = sSU; tRec.Destination = sRC;
tRec.LabelString = tr(['[(abs(w1) >= HW_recW1 || ts*HW_Ts >= HW_swingTimeout) && abs(alpha) > SU_captureAngle && ' okGuard ']']);
tRecBack = Stateflow.Transition(ch); tRecBack.Source = sRC; tRecBack.Destination = sSU;
tRecBack.LabelString = tr(['[abs(w1) <= HW_recExitW1 && abs(alpha) >= HW_recAlpha && ' okGuard ']']);
tSafe3 = Stateflow.Transition(ch); tSafe3.Source = sRC; tSafe3.Destination = sSF; tSafe3.LabelString = tr(safeGuard);
tArm1 = Stateflow.Transition(ch); tArm1.Source = sSU; tArm1.Destination = sAR; tArm1.LabelString = tr(armGuard);
tArm2 = Stateflow.Transition(ch); tArm2.Source = sST; tArm2.Destination = sAR; tArm2.LabelString = tr(armGuard);
tArm3 = Stateflow.Transition(ch); tArm3.Source = sRC; tArm3.Destination = sAR; tArm3.LabelString = tr(armGuard);
tArmBack = Stateflow.Transition(ch); tArmBack.Source = sAR; tArmBack.Destination = sSU;
tArmBack.LabelString = tr('[abs(theta0) <= HW_recArmDone && tk*HW_Ts < HW_maxRun && go ~= 0]');
tSafe4 = Stateflow.Transition(ch); tSafe4.Source = sAR; tSafe4.Destination = sSF; tSafe4.LabelString = tr(safeGuard);

%% Drive: volts -> PWM duty (0..255) + direction pins (same maths as the working firmware, SUPPLY_V = 12)
driveCode = strjoin({
 'function [duty, in1, in2] = drive(Vm)'
 '%#codegen'
 'duty = uint8(0); in1 = false; in2 = false;'
 'if HW_run ~= 0 && isfinite(Vm)'
 '    v = min(max(Vm, -12), 12);'
 '    d = min(255, round(abs(v) * 255 / 12));'
 '    if d > 0'
 '        duty = uint8(d);'
 '        if v > 0, in1 = true; else, in2 = true; end'
 '    end'
 'end'}, newline);
drv = [mdl '/Drive'];
add_block('simulink/User-Defined Functions/MATLAB Function', drv, 'Position', [680 80 790 150]);
setEMScript(drv, driveCode);
emc = rt.find('-isa', 'Stateflow.EMChart', 'Path', drv);
d = Stateflow.Data(emc); d.Name = 'HW_run'; d.Scope = 'Parameter';

pwm = [mdl '/Motor PWM (ENA, GPIO23)'];
d1  = [mdl '/IN1 (GPIO33)'];
d2  = [mdl '/IN2 (GPIO25)'];
add_block('arduinolib/PWM', pwm, 'Position', [880 70 980 110]);
add_block('arduinolib/Digital Output', d1, 'Position', [880 130 980 160]);
add_block('arduinolib/Digital Output', d2, 'Position', [880 180 980 210]);
set_param(pwm, 'pinNumber', '23');
set_param(d1, 'pinNumber', '33');
set_param(d2, 'pinNumber', '25');

%% Telemetry: 27-byte binary frame on the USB serial port (PC bridge decodes it)
% AA 55 | seq u16 | theta0 w0 alpha w1 Vm (single, little endian) | mode u8 | armed u8 | xor
packCode = strjoin({
 'function frame = pack(theta0, w0, alpha, w1, Vm, mode, armed)'
 '%#codegen'
 'persistent seq'
 'if isempty(seq), seq = uint16(0); end'
 'seq = seq + uint16(1);'
 'frame = zeros(27, 1, ''uint8'');'
 'frame(1) = uint8(170); frame(2) = uint8(85);'
 'frame(3:4) = typecast(seq, ''uint8'');'
 'frame(5:8)   = typecast(single(theta0), ''uint8'');'
 'frame(9:12)  = typecast(single(w0), ''uint8'');'
 'frame(13:16) = typecast(single(alpha), ''uint8'');'
 'frame(17:20) = typecast(single(w1), ''uint8'');'
 'frame(21:24) = typecast(single(Vm), ''uint8'');'
 'frame(25) = uint8(mode); frame(26) = uint8(armed);'
 'c = uint8(0);'
 'for i = 3:26'
 '    c = bitxor(c, frame(i));'
 'end'
 'frame(27) = c;'}, newline);
pk = [mdl '/Pack telemetry'];
add_block('simulink/User-Defined Functions/MATLAB Function', pk, 'Position', [680 260 800 380]);
setEMScript(pk, packCode);
tx = [mdl '/Serial Transmit (USB)'];
add_block('arduinolib/Serial Transmit', tx, 'Position', [880 290 990 350]);
set_param(tx, 'portNumber', '0', 'sendmode', 'write');

%% Start / stop command from the PC over the same USB serial port:  'G' = go,  '!' = stop (latched until reset)
rx = [mdl '/Serial Receive (USB)'];
add_block('arduinolib/Serial Receive', rx, 'Position', [40 270 150 330]);
set_param(rx, 'portNumber', '0', 'DataType', 'uint8', 'DataLengthOption', 'Length via dialog', ...
    'Datalength', '1', 'TimeOut', '0', 'SampleTime', num2str(Ts));
% Command bytes (one byte is read per 5 ms step):
%   'G'                  go (only honoured when idle)
%   '!'                  stop: latched until the chip is reset; also cancels a half-received message
%   'S' ii vvvvvvvv      set parameter number ii (2 hex digits, 0-based) to the single-precision value whose
%                        32 bits are vvvvvvvv (8 hex digits). Hex digits never collide with 'G', '!' or 'S'.
%                        The value is clamped to [lo hi] of TUN above; NaN/Inf and bad digits are ignored.
vecs = @(x) strjoin(arrayfun(@(v) sprintf('%.9g', v), x(:)', 'UniformOutput', false), ' ');
cmdCode = strjoin({
 'function [go, Pout] = cmd(d)'
 '%#codegen'
 'persistent goSeen stopped P st idx acc cnt'
 sprintf('NP = %d; LO = [%s]; HI = [%s];', NP, vecs(tunLo), vecs(tunHi))
 'if isempty(goSeen)'
 '    goSeen = false; stopped = false; st = uint8(0); idx = uint8(0); acc = uint32(0); cnt = uint8(0);'
 sprintf('    P = [%s];', vecs(tunDef))
 'end'
 'c = d(1);'
 'if c == uint8(33)'
 '    stopped = true; st = uint8(0);'
 'elseif st == 0'
 '    if c == uint8(71)'
 '        goSeen = true;'
 '    elseif c == uint8(83)'
 '        st = uint8(1);'
 '    end'
 'else'
 '    h = uint8(255);'
 '    if c >= 48 && c <= 57, h = c - 48; elseif c >= 65 && c <= 70, h = c - 55; end'
 '    if h > 15'
 '        st = uint8(0);'
 '    elseif st == 1'
 '        idx = bitshift(h, 4); st = uint8(2);'
 '    elseif st == 2'
 '        idx = idx + h; acc = uint32(0); cnt = uint8(0); st = uint8(3);'
 '    else'
 '        acc = bitor(bitshift(acc, 4), uint32(h)); cnt = cnt + 1;'
 '        if cnt >= 8'
 '            v = double(typecast(acc, ''single''));'
 '            i = double(idx) + 1;'
 '            if i <= NP && isfinite(v)'
 '                P(i) = min(max(v, LO(i)), HI(i));'
 '            end'
 '            st = uint8(0);'
 '        end'
 '    end'
 'end'
 'go = double(goSeen && ~stopped);'
 'Pout = P(:);'}, newline);
cm = [mdl '/Command decode'];
add_block('simulink/User-Defined Functions/MATLAB Function', cm, 'Position', [200 270 330 330]);
setEMScript(cm, cmdCode);
add_block('simulink/Sinks/Terminator', [mdl '/unused rx status'], 'Position', [200 350 220 370]);

%% Wiring
ph = @(b) get_param(b, 'PortHandles');
pE1 = ph(encA); pE2 = ph(encP); pS = ph(sens); pC = ph(sup); pD = ph(drv); pK = ph(pk);
add_line(mdl, pE1.Outport(1), pS.Inport(1), 'autorouting', 'on');
add_line(mdl, pE2.Outport(1), pS.Inport(2), 'autorouting', 'on');
for k = 1:5, add_line(mdl, pS.Outport(k), pC.Inport(k), 'autorouting', 'on'); end
pR = ph(rx); pM = ph(cm);
add_line(mdl, pR.Outport(1), pM.Inport(1), 'autorouting', 'on');                  % received byte -> decode
if numel(pR.Outport) > 1, add_line(mdl, pR.Outport(2), ph([mdl '/unused rx status']).Inport(1), 'autorouting', 'on'); end
add_line(mdl, pM.Outport(1), pC.Inport(6), 'autorouting', 'on');                  % go -> chart
add_line(mdl, pM.Outport(2), pC.Inport(7), 'autorouting', 'on');                  % tunable vector P -> chart
add_line(mdl, pC.Outport(1), pD.Inport(1), 'autorouting', 'on');                  % Vm -> Drive
add_line(mdl, pD.Outport(1), ph(pwm).Inport(1), 'autorouting', 'on');
add_line(mdl, pD.Outport(2), ph(d1).Inport(1), 'autorouting', 'on');
add_line(mdl, pD.Outport(3), ph(d2).Inport(1), 'autorouting', 'on');
add_line(mdl, pS.Outport(1), pK.Inport(1), 'autorouting', 'on');                  % theta0
add_line(mdl, pS.Outport(2), pK.Inport(2), 'autorouting', 'on');                  % w0
add_line(mdl, pS.Outport(3), pK.Inport(3), 'autorouting', 'on');                  % alpha
add_line(mdl, pS.Outport(4), pK.Inport(4), 'autorouting', 'on');                  % w1
add_line(mdl, pC.Outport(1), pK.Inport(5), 'autorouting', 'on');                  % Vm
add_line(mdl, pC.Outport(2), pK.Inport(6), 'autorouting', 'on');                  % mode
add_line(mdl, pS.Outport(5), pK.Inport(7), 'autorouting', 'on');                  % armed
add_line(mdl, pK.Outport(1), ph(tx).Inport(1), 'autorouting', 'on');

save_system(mdl, file);
fprintf('Built %s\n', file);

if opts.generate || opts.compile
    if opts.compile
        action = codertarget.data.getParameterValue(getActiveConfigSet(mdl), 'Runtime.BuildAction');
        if ~strcmp(action, 'Build')
            error('build_bigben_esp32:WouldUpload', 'Build action is "%s", refusing to compile (it would upload).', action);
        end
        set_param(mdl, 'GenCodeOnly', 'off');
    end
    old =Simulink.fileGenControl('get', 'CodeGenFolder');
    gen = fullfile(tempdir, 'bigben_esp32_codegen');
    if ~isfolder(gen), mkdir(gen); end
    Simulink.fileGenControl('set', 'CodeGenFolder', gen, 'CacheFolder', gen);
    cleanup = onCleanup(@() Simulink.fileGenControl('set', 'CodeGenFolder', old)); %#ok<NASGU>
    fprintf('Generating %s into %s (no upload) ...\n', ifelse(opts.compile, 'code + compile', 'code only'), gen);
    slbuild(mdl);
    fprintf('Code generation finished.\n');
end
close_system(mdl, 0);
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end

function s = tunReplace(s, names)
%TUNREPLACE Turn tunable names in chart code into elements of the vector P, e.g. SU_K -> P(4).
s = regexprep(s, 'HW_K\((\d)\)', 'HW_K$1');                  % HW_K(3) -> HW_K3
for i = 1:numel(names)
    s = regexprep(s, ['\<' names{i} '\>'], sprintf('P(%d)', i));
end
end

function setEMScript(blk, code)
rt = sfroot;
emc = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
emc.Script = code;
end
