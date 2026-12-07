function setup_identification_plant()
% Run from any folder. Creates a separate identification copy of plant.
% Never modifies the original SLX or the saved controller linearizations.
here = fileparts(mfilename('fullpath')); root = fileparts(here);
src = fullfile(root,'Modeling','Subsystems','BigBen_Plant.slx');
dst = fullfile(here,'BigBen_ID_Plant.slx');
assert(~isfile(dst),'Identification model already exists. Back it up/remove it before rebuilding.');
addpath(here,fullfile(root,'Modeling','Subsystems'),fullfile(root,'URDF'));
[params,motor] = bigben_parameters();
assignin('base','params',params); assignin('base','motor',motor);
copyfile(src,dst);
mdl = 'BigBen_ID_Plant';
try
    load_system(dst);
    set_param([mdl '/Joint_Arm'],'DampingCoefficient','params.b0');
    set_param([mdl '/Joint_Pendulum'],'DampingCoefficient','params.b1');
    for k = 0:1
        if k==0, link='Arm_Link'; else, link='Pendulum_Link'; end
        prefix=[mdl '/' link '/'];
        block=[prefix 'Inertia']; idx=num2str(k);
        set_param(block,'Mass',['params.m' idx], ...
            'MomentsOfInertia',['params.I' idx], ...
            'ProductsOfInertia',['params.P' idx]);
        % COM is already implemented by the import's rigid transform.
        % Do not set Inertia.CenterOfMass too: that would count the offset twice.
        set_param([prefix 'InertiaOriginTransform'], ...
            'TranslationCartesianOffset',['params.com' idx]);
    end
    set_param([mdl '/Arm_Link/Joint_Pendulum_OriginTransform'], ...
        'TranslationCartesianOffset','params.pivot1');
    % Use the model's existing torque input and position/rate outputs.
    save_system(mdl,dst);
    fprintf('Created %s\n',dst);
    fprintf('Next: update diagram, verify nominal equivalence, then add/verify friction torque wiring.\n');
catch ME
    if bdIsLoaded(mdl), close_system(mdl,0); end
    if isfile(dst), delete(dst); end
    rethrow(ME);
end
end
