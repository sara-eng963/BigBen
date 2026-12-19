function modelFile = build_bigben_coupled()
% Build the standalone, continuous four-state identification model.
folder = fileparts(mfilename('fullpath'));
addpath(folder);
name = 'BigBen_Coupled_ID';
modelFile = fullfile(folder,[name '.slx']);
if isfile(modelFile)
    error('Model already exists: %s. Move it before rebuilding.',modelFile);
end
new_system(name);
cleanup = onCleanup(@() close_system(name,0));
ws = get_param(name,'ModelWorkspace');
p = bigben_coupled_parameters();
parameterNames = fieldnames(p);
for k = 1:numel(parameterNames)
    assignin(ws,parameterNames{k},p.(parameterNames{k}));
end
set_param(name,'SolverType','Variable-step','Solver','ode45', ...
    'MaxStep','0.005','RelTol','1e-6','AbsTol','1e-8', ...
    'StopTime','3.5','SaveOutput','on','OutputSaveName','yout', ...
    'SaveTime','on','TimeSaveName','tout');

add_block('simulink/Sources/In1',[name '/V'], ...
    'Position',[35 35 65 55]);
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [name '/Coupled_Dynamics'],'Position',[360 180 610 760]);
chart = find(sfroot,'-isa','Stateflow.EMChart','Path',[name '/Coupled_Dynamics']);
assert(numel(chart)==1,'Could not locate MATLAB Function block.');
args = [{'V','theta1','w0','w1'}, parameterNames'];
chart.Script = sprintf(['function [dd0,dd1] = f(%s)\n' ...
    '[dd0,dd1] = coupled_dynamics(%s);\nend\n'], ...
    strjoin(args,','),strjoin(args,','));
for k = 1:numel(parameterNames)
    parameter = parameterNames{k};
    y = 100 + 38*k;
    add_block('simulink/Sources/Constant',[name '/' parameter], ...
        'Value',parameter,'Position',[90 y 190 y+20]);
    add_line(name,[parameter '/1'],sprintf('Coupled_Dynamics/%d',k+4), ...
        'autorouting','on');
end
add_line(name,'V/1','Coupled_Dynamics/1','autorouting','on');

integrators = {'w0','theta0','w1','theta1'};
positions = {[740 250 770 280],[890 250 920 280], ...
             [740 650 770 680],[890 650 920 680]};
for k = 1:4
    add_block('simulink/Continuous/Integrator',[name '/' integrators{k}], ...
        'Position',positions{k});
end
set_param([name '/theta1'],'InitialCondition','pi');
add_line(name,'Coupled_Dynamics/1','w0/1','autorouting','on');
add_line(name,'w0/1','theta0/1','autorouting','on');
add_line(name,'Coupled_Dynamics/2','w1/1','autorouting','on');
add_line(name,'w1/1','theta1/1','autorouting','on');
add_line(name,'w0/1','Coupled_Dynamics/3','autorouting','on');
add_line(name,'w1/1','Coupled_Dynamics/4','autorouting','on');
add_line(name,'theta1/1','Coupled_Dynamics/2','autorouting','on');

add_block('simulink/Math Operations/Bias',[name '/Hanging_Zero'], ...
    'Bias','-pi','Position',[1020 650 1080 680]);
add_line(name,'theta1/1','Hanging_Zero/1','autorouting','on');
outputs = {'arm_position','arm_velocity', ...
           'pendulum_position','pendulum_velocity'};
sources = {'theta0/1','w0/1','Hanging_Zero/1','w1/1'};
for k = 1:4
    y = 200+110*k;
    add_block('simulink/Sinks/Out1',[name '/' outputs{k}], ...
        'Position',[1220 y 1250 y+20]);
    add_line(name,sources{k},[outputs{k} '/1'],'autorouting','on');
end
set_param(name,'SimulationCommand','Update');
save_system(name,modelFile);
end
