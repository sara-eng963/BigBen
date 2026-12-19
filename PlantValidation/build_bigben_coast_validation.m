function modelFile = build_bigben_coast_validation()
%BUILD_BIGBEN_COAST_VALIDATION Test motor-disconnected coast after a pulse.
% Copy the full pulse validation model and force motor torque to zero only
% when the commanded voltage is zero. The original model is unchanged.
folder = fileparts(mfilename('fullpath'));
root = fileparts(folder);
addpath(root,folder,fullfile(root,'Modeling'), ...
    fullfile(root,'Modeling','Subsystems'));
model = 'BigBen_Simscape_Pulse_Coast_ID';
source = fullfile(folder,'BigBen_Simscape_Pulse_ID.slx');
modelFile = fullfile(folder,[model '.slx']);
assert(isfile(source),'Build the original pulse validation model first.');
if isfile(modelFile)
    error('Model already exists: %s',modelFile);
end
copyfile(source,modelFile);
load_system(modelFile);
cleanup = onCleanup(@() close_system(model,0));

plant = get_param([model '/Subsystem'],'PortHandles');
torqueLine = get_param(plant.Inport(1),'Line');
assert(torqueLine ~= -1,'Expected motor torque connection is missing.');
delete_line(torqueLine);
add_block('simulink/Signal Routing/Switch',[model '/Coast at zero volts'], ...
    'Position',[420 380 470 440], ...
    'Criteria','u2 > Threshold','Threshold','1e-6');
add_block('simulink/Math Operations/Abs',[model '/Voltage magnitude'], ...
    'Position',[350 445 390 465]);
add_block('simulink/Sources/Constant',[model '/Zero motor torque'], ...
    'Value','0','Position',[350 485 390 505]);
add_line(model,'Electromechanical/1','Coast at zero volts/1', ...
    'autorouting','on');
add_line(model,'V/1','Voltage magnitude/1','autorouting','on');
add_line(model,'Voltage magnitude/1','Coast at zero volts/2', ...
    'autorouting','on');
add_line(model,'Zero motor torque/1','Coast at zero volts/3', ...
    'autorouting','on');
add_line(model,'Coast at zero volts/1','Subsystem/1', ...
    'autorouting','on');
save_system(model,modelFile);
end
