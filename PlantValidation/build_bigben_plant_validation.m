function modelFile = build_bigben_plant_validation()
%BUILD_BIGBEN_PLANT_VALIDATION Make a pulse-test copy of the working model.
% Retain the original Simscape solver configuration, plant and motor. The
% recorded voltage enters the motor directly; controllers and friction
% compensation cannot alter it. Outputs match BigBen_Coupled_ID.
folder = fileparts(mfilename('fullpath'));
root = fileparts(folder);
addpath(root,folder,fullfile(root,'Modeling'), ...
    fullfile(root,'Modeling','Subsystems'));
model = 'BigBen_Simscape_Pulse_ID';
modelFile = fullfile(folder,[model '.slx']);
if isfile(modelFile)
    error('Model already exists: %s',modelFile);
end
copyfile(fullfile(root,'Modeling','BigBen_Controller_Test.slx'),modelFile);
load_system(modelFile);
cleanup = onCleanup(@() close_system(model,0));
set_param(model,'StopTime','3.5','MaxStep','0.005');
set_param([model '/Controller'],'Value','4');

% Disconnect the controller output from the motor. This preserves the
% motor's arm-speed back-EMF connection and all plant mechanics.
motorPorts = get_param([model '/Electromechanical'],'PortHandles');
voltageLine = get_param(motorPorts.Inport(2),'Line');
if voltageLine ~= -1
    delete_line(voltageLine);
end
delete_block([model '/From15']);
add_block('simulink/Sources/In1',[model '/V'], ...
    'Position',[50 410 80 430]);
add_line(model,'V/1','Electromechanical/2','autorouting','on');

add_block('simulink/Math Operations/Gain',[model '/Arm_Position'], ...
    'Gain','1','Position',[850 425 900 445]);
add_block('simulink/Math Operations/Gain',[model '/Arm_Velocity'], ...
    'Gain','1','Position',[850 465 900 485]);
add_block('simulink/Math Operations/Bias',[model '/Hanging_Zero'], ...
    'Bias','-pi','Position',[850 505 900 525]);
add_block('simulink/Math Operations/Gain',[model '/Pendulum_Velocity'], ...
    'Gain','1','Position',[850 545 900 565]);
add_line(model,'Demux/1','Arm_Position/1','autorouting','on');
add_line(model,'Demux1/1','Arm_Velocity/1','autorouting','on');
add_line(model,'Demux/2','Hanging_Zero/1','autorouting','on');
add_line(model,'Demux1/2','Pendulum_Velocity/1', ...
    'autorouting','on');

outputs = {'arm_position','arm_velocity', ...
    'pendulum_position','pendulum_velocity'};
sources = {'Arm_Position','Arm_Velocity', ...
    'Hanging_Zero','Pendulum_Velocity'};
for k = 1:4
    y = 425+40*(k-1);
    add_block('simulink/Sinks/Out1',[model '/' outputs{k}], ...
        'Position',[975 y 1005 y+20]);
    add_line(model,[sources{k} '/1'],[outputs{k} '/1'], ...
        'autorouting','on');
end
save_system(model,modelFile);
end
