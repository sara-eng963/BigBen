function build_bigben_coupled()
% Create a NEW mathematical Simulink model; no CAD or Simscape required.
% Run from MATLAB after extracting all files into one folder.
here = fileparts(mfilename('fullpath'));
mdl = 'BigBen_Coupled_ID';
dst = fullfile(here,[mdl '.slx']);
if isfile(dst) || bdIsLoaded(mdl)
    error('Model already exists or is loaded. Back it up before rebuilding.');
end
p = bigben_coupled_parameters();
names = {'J0','J1r','J1t','J1a','m1','L0','l1','g', ...
         'Kt','Ke','Rm','b0','Fc0','b1','Fc1','eps0','eps1'};
new_system(mdl);
try
    ws = get_param(mdl,'ModelWorkspace');
    f = fieldnames(p);
    for k=1:numel(f)
        assignin(ws,f{k},p.(f{k}));
    end
    set_param(mdl,'SolverType','Variable-step','Solver','ode45',...
        'MaxStep','0.005','RelTol','1e-6','AbsTol','1e-8','StopTime','3.5');

    add_block('simulink/Sources/In1',[mdl '/V'],...
        'Position',[35 48 65 62],'Port','1');
    fn = [mdl '/Coupled_Dynamics'];
    add_block('simulink/User-Defined Functions/MATLAB Function',fn,...
        'Position',[315 34 510 735]);
    root = sfroot;
    chart = root.find('-isa','Stateflow.EMChart','Path',fn);
    assert(isscalar(chart),'Cannot find MATLAB Function chart.');
    chart.Script = fileread(fullfile(here,'coupled_dynamics.m'));

    % One Constant block per tunable physical parameter.
    for k=1:numel(names)
        y = 180 + (k-1)*32;
        add_block('simulink/Sources/Constant',[mdl '/' names{k}],...
            'Value',names{k},'Position',[65 y 145 y+22]);
    end

    add_block('simulink/Continuous/Integrator',[mdl '/ArmVelocity'],...
        'InitialCondition','w0_initial','Position',[595 100 625 130]);
    add_block('simulink/Continuous/Integrator',[mdl '/ArmPosition'],...
        'InitialCondition','theta0_initial','Position',[685 100 715 130]);
    add_block('simulink/Continuous/Integrator',[mdl '/PendulumVelocity'],...
        'InitialCondition','w1_initial','Position',[595 390 625 420]);
    add_block('simulink/Continuous/Integrator',[mdl '/PendulumPosition'],...
        'InitialCondition','theta1_initial','Position',[685 390 715 420]);
    add_block('simulink/Math Operations/Bias',[mdl '/HangingReference'],...
        'Bias','-pi','Position',[775 390 825 420]);

    % Outport convention matches the CSV logger, pendulum zero at hanging.
    outNames = {'arm_position','arm_velocity','pendulum_position','pendulum_velocity'};
    ys = [115 170 405 465];
    for k=1:4
        add_block('simulink/Sinks/Out1',[mdl '/' outNames{k}],...
            'Port',num2str(k),'Position',[900 ys(k)-7 930 ys(k)+7]);
    end

    wire(mdl,'V/1','Coupled_Dynamics/1');
    wire(mdl,'PendulumPosition/1','Coupled_Dynamics/2');
    wire(mdl,'ArmVelocity/1','Coupled_Dynamics/3');
    wire(mdl,'PendulumVelocity/1','Coupled_Dynamics/4');
    for k=1:numel(names)
        wire(mdl,[names{k} '/1'],sprintf('Coupled_Dynamics/%d',k+4));
    end
    wire(mdl,'Coupled_Dynamics/1','ArmVelocity/1');
    wire(mdl,'Coupled_Dynamics/2','PendulumVelocity/1');
    wire(mdl,'ArmVelocity/1','ArmPosition/1');
    wire(mdl,'PendulumVelocity/1','PendulumPosition/1');
    wire(mdl,'ArmPosition/1','arm_position/1');
    wire(mdl,'ArmVelocity/1','arm_velocity/1');
    wire(mdl,'PendulumPosition/1','HangingReference/1');
    wire(mdl,'HangingReference/1','pendulum_position/1');
    wire(mdl,'PendulumVelocity/1','pendulum_velocity/1');

    % Compile/update to catch any incompatible block parameters before saving.
    set_param(mdl,'SimulationCommand','update');
    save_system(mdl,dst);
    open_system(mdl);
    fprintf('Created %s\n',dst);
catch ME
    if bdIsLoaded(mdl), close_system(mdl,0); end
    rethrow(ME);
end
end

function wire(mdl,src,dst)
add_line(mdl,src,dst,'autorouting','on');
end
