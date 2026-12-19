function build_supervisor()
%BUILD_SUPERVISOR Rebuild the Stateflow hybrid supervisor of BigBen_Hybrid (reproducible, R2025b).
% The chart is the same logic that runs on the ESP32 (Hardware/build_bigben_esp32.m), so the simulation
% and the hardware supervisor can be explained together in the report. It also removes two leftovers of
% the early model that hardware does not have: the arm friction-compensation voltage in 'Motor command'
% and the duplicate swing-up built from blocks ('Swing_up_Blocks' + 'Manual Switch').
%
% States:  SWING_UP   energy swing-up law + one-shot start kick (swing-up law inside the state)
%          STABILIZATION  selected balance controller (PID / PP / LQR) via V_stab
%          RECOVERY   motor off, arm braked, until the pendulum hangs low and calm, then swing-up again
%          ARM_RETURN arm past the soft limit: P+D drives the arm back, then swing-up resumes
%          SAFE_STOP  latching: arm hard limit, run-time limit
% Guards (all parameters come from Control/design_swingup.m):
%   SWING_UP -> STABILIZATION  |alpha| <= SU_captureAngle && |w1| <= SU_captureSpeed   (capture region)
%   STABILIZATION -> SWING_UP  |alpha| >= SU_exitAngle                                  (fall-back)
%   SWING_UP -> RECOVERY       (|w1| >= HW_recW1 || swing time >= HW_swingTimeout) && |alpha| > SU_captureAngle
%   RECOVERY -> SWING_UP       |w1| <= HW_recExitW1 && |alpha| >= HW_recAlpha
%   any -> ARM_RETURN          HW_armSoft <= |theta0| < HW_armHard;   ARM_RETURN -> SWING_UP  |theta0| <= HW_recArmDone
%   any -> SAFE_STOP           |theta0| >= HW_armHard || run time >= HW_maxRun
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(root, 'Modeling')), fullfile(root, 'Control'), fullfile(root, 'URDF', 'BigBen', 'meshes'));
mdl = 'BigBen_Hybrid';
load_system(mdl);
chartPath = [mdl '/Hybrid_Controller'];

%% 1. Chart interface: keep the input/output ports (so the wiring stays), rename to the chip names
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.Chart', 'Path', chartPath);
delete(ch.find('-isa', 'Stateflow.Transition'));
delete(ch.find('-isa', 'Stateflow.State'));
delete(ch.find('-isa', 'Stateflow.Junction'));
for d = ch.find('-isa', 'Stateflow.Data').'
    if strcmp(d.Scope, 'Parameter') || strcmp(d.Scope, 'Local'), delete(d); end
end
rename = {'dtheta0', 'w0'; 'theta1', 'alpha'; 'dtheta1', 'w1'};     % theta1 here is the corrected angle alpha
for i = 1:size(rename, 1)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', rename{i,1});
    if ~isempty(d), d.Name = rename{i,2}; end      % already renamed on a re-run
end
ch.ChartUpdate = 'DISCRETE';  ch.SampleTime = '0.001';  ch.ActionLanguage = 'MATLAB';
params = {'SU_Jp','SU_mgl','SU_Etarget','SU_K','SU_Kp_arm','SU_Kd_arm','SU_captureAngle','SU_captureSpeed', ...
    'SU_exitAngle','HW_Ts','HW_Vmax','HW_VmaxStab','HW_kickV','HW_kickT','HW_recW1','HW_recExitW1','HW_recAlpha', ...
    'HW_swingTimeout','HW_brake','HW_armSoft','HW_armHard','HW_recKp','HW_recKd','HW_recVmax','HW_recArmDone','HW_maxRun'};
for i = 1:numel(params)
    d = Stateflow.Data(ch);  d.Name = params{i};  d.Scope = 'Parameter';
end
for name = {'tk', 'ts'}                     % tk: steps since start, ts: steps in the current swing-up
    d = Stateflow.Data(ch);  d.Name = name{1};  d.Scope = 'Local';  d.Props.InitialValue = '0';
end

%% 2. States (same actions as the chip chart)
nl = newline;
swing = strjoin({'SWING_UP', 'entry,during:', ...
    '    tk = tk + 1;', ...
    '    ts = ts + 1;', ...
    '    Vm = SU_K*(SU_Etarget - (0.5*SU_Jp*w1^2 + SU_mgl*(1+cos(alpha)))) * w1*cos(alpha);', ...
    '    Vm = Vm - SU_Kp_arm*theta0 - SU_Kd_arm*w0;', ...
    '    if abs(w1) < 0.15 && abs(alpha) > 2.5 && ts*HW_Ts < HW_kickT', ...   % one-shot start kick: only while the pendulum is still, at most 0.3 s (same condition as the chip)
    '        Vm = Vm + HW_kickV;', ...
    '    end', ...
    '    Vm = min(max(Vm,-HW_Vmax),HW_Vmax);', ...
    '    mode = 1;'}, nl);
stab = strjoin({'STABILIZATION', 'entry,during:', ...
    '    tk = tk + 1;', ...
    '    ts = 0;', ...
    '    Vm = min(max(V_stab,-HW_VmaxStab),HW_VmaxStab);', ...
    '    mode = 2;'}, nl);
safe = strjoin({'SAFE_STOP', 'entry,during:', ...
    '    if abs(w0) > 0.5', ...
    '        Vm = -HW_brake*min(max(w0/1,-1),1);', ...
    '    else', ...
    '        Vm = 0;', ...
    '    end', ...
    '    mode = 3;'}, nl);
recov = strjoin({'RECOVERY', 'entry,during:', ...
    '    tk = tk + 1;', ...
    '    ts = 0;', ...
    '    if abs(w0) > 0.5', ...
    '        Vm = -HW_brake*min(max(w0/1,-1),1);', ...
    '    else', ...
    '        Vm = 0;', ...
    '    end', ...
    '    mode = 4;'}, nl);
armret = strjoin({'ARM_RETURN', 'entry,during:', ...
    '    tk = tk + 1;', ...
    '    ts = 0;', ...
    '    Vm = -(HW_recKp*theta0 + HW_recKd*w0);', ...
    '    Vm = min(max(Vm,-HW_recVmax),HW_recVmax);', ...
    '    mode = 5;'}, nl);
sSU = Stateflow.State(ch); sSU.Position = [40 40 470 150];  sSU.LabelString = swing;
sST = Stateflow.State(ch); sST.Position = [40 260 470 110]; sST.LabelString = stab;
sRC = Stateflow.State(ch); sRC.Position = [600 40 220 130]; sRC.LabelString = recov;
sAR = Stateflow.State(ch); sAR.Position = [600 220 220 110]; sAR.LabelString = armret;
sSF = Stateflow.State(ch); sSF.Position = [600 390 220 100]; sSF.LabelString = safe;

%% 3. Transitions
t0 = Stateflow.Transition(ch);  t0.Destination = sSU;  t0.DestinationOClock = 0;
t0.SourceEndpoint = t0.DestinationEndpoint - [0 30];
okGuard   = 'abs(theta0) < HW_armSoft && tk*HW_Ts < HW_maxRun';
safeGuard = '[abs(theta0) >= HW_armHard || tk*HW_Ts >= HW_maxRun]';
armGuard  = '[abs(theta0) >= HW_armSoft && abs(theta0) < HW_armHard && tk*HW_Ts < HW_maxRun]';
addT(ch, sSU, sST, ['[abs(alpha) <= SU_captureAngle && abs(w1) <= SU_captureSpeed && ' okGuard ']']);   % capture
addT(ch, sST, sSU, ['[abs(alpha) >= SU_exitAngle && ' okGuard ']']);                                    % fall-back
addT(ch, sSU, sRC, ['[(abs(w1) >= HW_recW1 || ts*HW_Ts >= HW_swingTimeout) && abs(alpha) > SU_captureAngle && ' okGuard ']']);
addT(ch, sRC, sSU, ['[abs(w1) <= HW_recExitW1 && abs(alpha) >= HW_recAlpha && ' okGuard ']']);
addT(ch, sSU, sAR, armGuard);  addT(ch, sST, sAR, armGuard);  addT(ch, sRC, sAR, armGuard);
addT(ch, sAR, sSU, '[abs(theta0) <= HW_recArmDone && tk*HW_Ts < HW_maxRun]');
for s = [sSU sST sRC sAR], addT(ch, s, sSF, safeGuard); end

%% 4. Motor command: remove the arm friction-compensation voltage (the ESP32 applies none)
mc = [mdl '/Motor command'];
if exists_block([mdl '/Motor velocity'])
    delete_line_of(mdl, 'Motor velocity');  delete_block([mdl '/Motor velocity']);   % its only use was the compensation
end
if exists_block([mc '/Friction voltage'])
    for n = {'Friction voltage', 'Transition', 'Sum'}
        delete_line_of(mc, n{1});  delete_block([mc '/' n{1}]);
    end
    delete_line_of(mc, 'Arm speed');  delete_block([mc '/Arm speed']);
    add_line(mc, 'Request/1', 'Zero voltage bypass/1', 'autorouting', 'on');
end
set_param([mc '/Supply limit'], 'UpperLimit', 'HW_Vmax', 'LowerLimit', '-HW_Vmax');

%% 5. Remove the duplicate swing-up built from blocks and the manual switch
if exists_block([mdl '/Manual Switch'])
    delete_line_of(mdl, 'Manual Switch');
    for n = {'Swing_up_Blocks', 'From18', 'From19'}
        delete_line_of(mdl, n{1});  delete_block([mdl '/' n{1}]);
    end
    delete_block([mdl '/Manual Switch']);
    add_line(mdl, 'Swing_up/1', 'Goto13/1', 'autorouting', 'on');   % tag 'Swing' feeds selector mode 5
end

%% 6. Log the supervisor mode and save (R2025b)
ph = get_param(chartPath, 'PortHandles');
set_param(ph.Outport(2), 'DataLogging', 'on', 'DataLoggingName', 'mode', 'DataLoggingNameMode', 'Custom');
pm = get_param(mc, 'PortHandles');                                  % applied motor voltage, whichever selector mode is active
set_param(pm.Outport(1), 'DataLogging', 'on', 'DataLoggingName', 'V', 'DataLoggingNameMode', 'Custom');
save_system(mdl);
for sub = {'BigBen_Plant', 'Electromechanical', 'Lqr', 'Pid_Controller', 'Pole_Placement'}   % referenced models: store as R2025b
    load_system(sub{1});  save_system(sub{1});
end
fprintf('Supervisor rebuilt; %s and its referenced models saved as R2025b.\n', mdl);
end

function addT(ch, src, dst, label)
t = Stateflow.Transition(ch);  t.Source = src;  t.Destination = dst;  t.LabelString = label;
end

function delete_line_of(sys, blockName)
% Delete every line connected to a block, both directions.
ph = get_param([sys '/' blockName], 'PortHandles');
for p = [ph.Inport, ph.Outport]
    l = get_param(p, 'Line');
    if l > 0, delete_line(l); end
end
end

function tf = exists_block(path)
tf = getSimulinkBlockHandle(path) > 0;
end
