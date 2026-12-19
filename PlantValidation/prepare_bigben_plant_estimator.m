function si = prepare_bigben_plant_estimator(model)
%PREPARE_BIGBEN_PLANT_ESTIMATOR Import measured pulses for visual comparison.
% This creates experiments only. It does not estimate parameters or simulate.
folder = fileparts(mfilename('fullpath'));
root = fileparts(folder);
if nargin < 1 || isempty(model)
    model = 'BigBen_Simscape_Pulse_ID';
end
coupled = fullfile(fileparts(root),'ParameterEstimation','Coupled');
assert(isfolder(fullfile(coupled,'data','estimation')), ...
    'Coupled identification data folder was not found: %s',coupled);
addpath(folder,coupled);
modelFile = fullfile(folder,[model '.slx']);
assert(isfile(modelFile),'Run build_bigben_plant_validation first.');
load_system(modelFile);
data = load_bigben_coupled_data();

si = sdo.SessionInterface(model,'ParameterEstimation');
names = {'test_3V','test_neg3V','test_5V','test_neg5V', ...
    'test_8V','test_4V','test_neg4V'};
outputs = {'arm_position','arm_velocity', ...
    'pendulum_position','pendulum_velocity'};
sources = {'Arm_Position','Arm_Velocity', ...
    'Hanging_Zero','Pendulum_Velocity'};
experiments = sdo.Experiment.empty(0,1);
for k = 1:numel(names)
    trial = data.(names{k});
    experiment = sdo.Experiment(model);
    experiment.Name = names{k};
    if k <= 5
        experiment.Description = ['Estimation recording: ' names{k}];
    else
        experiment.Description = ['Held-out recording: ' names{k}];
    end
    voltage = Simulink.SimulationData.Signal;
    voltage.Name = 'V';
    voltage.BlockPath = [model '/V'];
    voltage.PortType = 'outport';
    voltage.PortIndex = 1;
    voltage.Values = trial.input;
    experiment.InputData = voltage;
    measured = Simulink.SimulationData.Signal.empty(0,1);
    for j = 1:numel(outputs)
        signal = Simulink.SimulationData.Signal;
        signal.Name = outputs{j};
        signal.Values = trial.(outputs{j});
        signal.BlockPath = [model '/' sources{j}];
        signal.PortType = 'outport';
        signal.PortIndex = 1;
        measured(j,1) = signal;
    end
    experiment.OutputData = measured;
    experiments(k,1) = experiment;
end
si.Experiments = experiments;
end
