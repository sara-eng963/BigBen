function build_bigben_hil()
%BUILD_BIGBEN_HIL Generate Hardware/BigBen_HIL.slx (hardware-in-the-loop model).
% Does not touch the team's models. Refuses to overwrite an existing file, so
% back up or delete the old one first.
%
% Model:  ESP32 hardware block -> Unpack -> Stateflow supervisor -> u back to hardware
% Supervisor states: SWING_UP, STABILIZATION, SAFE_STOP. The swing-up law and the
% capture/exit thresholds (SU_*) are the team's; the three stabilizing controllers
% are one gain vector HW_K = [k_theta0 k_w0 k_alpha k_w1 k_z] chosen by bigben_hil_run.

here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'MATLAB'));
mdl = 'BigBen_HIL';
file = fullfile(here, [mdl '.slx']);
if isfile(file)
    error('build_bigben_hil:Exists', '%s already exists. Back it up or delete it first.', file);
end
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'HW_Ts', 'StopTime', 'HW_stopTime');

%% Hardware block
hw = [mdl '/ESP32 hardware'];
add_block('simulink/User-Defined Functions/MATLAB System', hw, 'Position', [260 100 420 190]);
set_param(hw, 'System', 'BigBenHardware');
set_param(hw, 'ComPort', 'HW_comPort', 'Enable', 'HW_enable', 'SimMode', 'HW_sim', ...
    'SimTheta0', 'HW_simTheta0', 'SimTheta1', 'HW_simTheta1', ...
    'DrawEvery', 'HW_drawEvery', 'DashPort', 'HW_dashPort', 'Ts', 'HW_Ts');

un = [mdl '/Unpack'];
add_block('simulink/Signal Routing/Demux', un, 'Outputs', '7', 'Position', [470 70 475 250]);
add_block('simulink/Sinks/Terminator', [mdl '/unused enabled'], 'Position', [540 222 560 238]);
add_block('simulink/Sinks/Terminator', [mdl '/unused t'], 'Position', [540 252 560 268]);

%% Stateflow supervisor
sup = [mdl '/Hybrid supervisor'];
add_block('sflib/Chart', sup, 'Position', [620 90 800 200]);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.Chart', 'Path', sup);
ch.ChartUpdate = 'DISCRETE';
ch.SampleTime = 'HW_Ts';
ch.ActionLanguage = 'MATLAB';

% Inputs (port order = creation order), then outputs, parameters, local data
for name = {'theta0', 'w0', 'alpha', 'w1', 'fault'}
    d = Stateflow.Data(ch); d.Name = name{1}; d.Scope = 'Input';
end
for name = {'Vm', 'mode'}
    d = Stateflow.Data(ch); d.Name = name{1}; d.Scope = 'Output';
end
for name = {'SU_Jp', 'SU_mgl', 'SU_Etarget', 'SU_K', 'SU_Kp_arm', 'SU_Kd_arm', ...
        'SU_captureAngle', 'SU_captureSpeed', 'SU_exitAngle', ...
        'HW_Vmax', 'HW_armSoft', 'HW_swingEnable', 'HW_Ts', 'HW_Vfric', 'HW_eps0', 'HW_Vdead', 'HW_kickV', 'HW_capW0', 'HW_brake', 'HW_capArm', 'HW_capBand', 'HW_VmaxStab', 'HW_Ke'}
    d = Stateflow.Data(ch); d.Name = name{1}; d.Scope = 'Parameter';
end
d = Stateflow.Data(ch); d.Name = 'HW_K'; d.Scope = 'Parameter'; d.Props.Array.Size = '5';
d = Stateflow.Data(ch); d.Name = 'z'; d.Scope = 'Local'; d.Props.InitialValue = '0';

nl = newline;
swing = strjoin({'SWING_UP', 'entry,during:', ...
    '    if HW_swingEnable ~= 0', ...
    '        Vm = SU_K*(SU_Etarget - (0.5*SU_Jp*w1^2 + SU_mgl*(1+cos(alpha)))) * w1*cos(alpha);', ...
    '        Vm = Vm - SU_Kp_arm*theta0 - SU_Kd_arm*w0;', ...
    '        if abs(w1) < 0.15 && abs(alpha) > 2.5', ...
    '            Vm = Vm + HW_kickV*(1 - 2*double(theta0 > 0));', ...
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
    '    if fault == 0 && abs(w0) > 0.5', ...
    '        Vm = -HW_brake*min(max(w0/1,-1),1);', ...
    '    else', ...
    '        Vm = 0;', ...
    '    end', ...
    '    mode = 3;'}, nl);

sSU = Stateflow.State(ch);   sSU.Position = [40 120 470 150];  sSU.LabelString = swing;
sST = Stateflow.State(ch);   sST.Position = [40 330 470 150];  sST.LabelString = stab;
sSF = Stateflow.State(ch);   sSF.Position = [600 230 200 90];  sSF.LabelString = safe;

t0 = Stateflow.Transition(ch);
t0.Destination = sSU; t0.DestinationOClock = 0;
t0.SourceEndpoint = t0.DestinationEndpoint - [0 30];

safeGuard = '[fault ~= 0 || abs(theta0) >= HW_armSoft]';
okGuard   = 'fault == 0 && abs(theta0) < HW_armSoft';
tCapture = Stateflow.Transition(ch); tCapture.Source = sSU; tCapture.Destination = sST;
tCapture.LabelString = ['[abs(alpha) <= SU_captureAngle && ((HW_capBand <= 0 && abs(w1) <= SU_captureSpeed) || (HW_capBand > 0 && abs(w1 + 10*alpha) <= HW_capBand)) && abs(w0) <= HW_capW0 && abs(theta0) <= HW_capArm && ' okGuard ']'];
tExit = Stateflow.Transition(ch); tExit.Source = sST; tExit.Destination = sSU;
tExit.LabelString = ['[abs(alpha) >= SU_exitAngle && ' okGuard ']'];
tSafe1 = Stateflow.Transition(ch); tSafe1.Source = sSU; tSafe1.Destination = sSF; tSafe1.LabelString = safeGuard;
tSafe2 = Stateflow.Transition(ch); tSafe2.Source = sST; tSafe2.Destination = sSF; tSafe2.LabelString = safeGuard;

%% Wiring
pHW = get_param(hw, 'PortHandles');
pUn = get_param(un, 'PortHandles');
pSup = get_param(sup, 'PortHandles');
pT1 = get_param([mdl '/unused enabled'], 'PortHandles');
pT2 = get_param([mdl '/unused t'], 'PortHandles');
assert(numel(pHW.Inport) == 2 && numel(pHW.Outport) == 1, 'Hardware block ports not created.');
add_line(mdl, pHW.Outport(1), pUn.Inport(1), 'autorouting', 'on');
for k = 1:5                                       % theta0, w0, alpha, w1, fault
    add_line(mdl, pUn.Outport(k), pSup.Inport(k), 'autorouting', 'on');
end
add_line(mdl, pUn.Outport(6), pT1.Inport(1), 'autorouting', 'on');
add_line(mdl, pUn.Outport(7), pT2.Inport(1), 'autorouting', 'on');
add_line(mdl, pSup.Outport(1), pHW.Inport(1), 'autorouting', 'on');   % Vm -> u
add_line(mdl, pSup.Outport(2), pHW.Inport(2), 'autorouting', 'on');   % mode

save_system(mdl, file);
close_system(mdl, 0);
fprintf('Built %s\n', file);
end
