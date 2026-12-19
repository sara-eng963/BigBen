function apply_zero_voltage_coast()
%APPLY_ZERO_VOLTAGE_COAST Match motor-off behavior in coupled ID data.
% At exactly zero commanded voltage, motor torque is zero. At nonzero
% voltage, retain the original Kt/Rm*(V-Ke*w0) motor relation. This edits
% only this R2025a copy's shared Electromechanical subsystem.
model = 'Electromechanical';
load_system(model);
if getSimulinkBlockHandle([model '/Coast switch']) ~= -1
    return
end
gainBlock = find_system(model,'SearchDepth',1,'Name','Kt/Rm');
assert(isscalar(gainBlock),'Expected one motor torque gain block.');
gain = get_param(gainBlock{1},'PortHandles');
oldLine = get_param(gain.Outport(1),'Line');
assert(oldLine ~= -1,'Expected motor torque line was not found.');
delete_line(oldLine);
set_param([model '/Torque'],'Position',[380 50 410 70]);
add_block('simulink/Signal Routing/Switch',[model '/Coast switch'], ...
    'Position',[270 20 320 100], ...
    'Criteria','u2 > Threshold','Threshold','1e-6');
add_block('simulink/Math Operations/Abs',[model '/Voltage magnitude'], ...
    'Position',[180 105 220 125]);
add_block('simulink/Sources/Constant',[model '/Zero torque'], ...
    'Value','0','Position',[180 155 220 175]);
coast = get_param([model '/Coast switch'],'PortHandles');
add_line(model,gain.Outport(1),coast.Inport(1),'autorouting','on');
add_line(model,'Voltage/1','Voltage magnitude/1','autorouting','on');
add_line(model,'Voltage magnitude/1','Coast switch/2', ...
    'autorouting','on');
add_line(model,'Zero torque/1','Coast switch/3','autorouting','on');
add_line(model,'Coast switch/1','Torque/1','autorouting','on');
save_system(model);
end
