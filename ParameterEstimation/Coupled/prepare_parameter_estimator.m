function si = prepare_parameter_estimator()
% Prepare the official Parameter Estimator app without starting estimation.
% Run without an output argument to open the populated app.
folder = fileparts(mfilename('fullpath'));
addpath(folder);
model = 'BigBen_Coupled_ID';
load_system(fullfile(folder,[model '.slx']));
data = load_bigben_coupled_data();

si = sdo.SessionInterface(model,'ParameterEstimation');
names = {'J0','Ke','b0','Fc0'};
minimum = [1e-6 1e-6 0 0];
scale = [0.005 0.4 0.008 0.15];
parameters = sdo.getParameterFromModel(model,names);
for k = 1:numel(parameters)
    parameters(k).Minimum = minimum(k);
    parameters(k).Maximum = Inf;
    parameters(k).Scale = scale(k);
    parameters(k).Free = true;
end
si.Parameters = parameters;

trials = {'test_3V','test_neg3V','test_5V','test_neg5V','test_8V'};
outputs = {'arm_position','arm_velocity', ...
           'pendulum_position','pendulum_velocity'};
sourceBlocks = {'theta0','w0','Hanging_Zero','w1'};
experiments = sdo.Experiment.empty(0,1);
for k = 1:numel(trials)
    trial = data.(trials{k});
    experiment = sdo.Experiment(model);
    experiment.Name = trials{k};
    experiment.Description = ['Corrected coupled data: ' trials{k}];
    inputSignal = Simulink.SimulationData.Signal;
    inputSignal.Name = 'V';
    inputSignal.BlockPath = [model '/V'];
    inputSignal.PortType = 'outport';
    inputSignal.PortIndex = 1;
    inputSignal.Values = trial.input;
    experiment.InputData = inputSignal;
    measured = Simulink.SimulationData.Signal.empty(0,1);
    for j = 1:numel(outputs)
        signal = Simulink.SimulationData.Signal;
        signal.Name = outputs{j};
        signal.Values = trial.(outputs{j});
        signal.BlockPath = [model '/' sourceBlocks{j}];
        signal.PortType = 'outport';
        signal.PortIndex = 1;
        measured(j,1) = signal;
    end
    experiment.OutputData = measured;
    experiments(k,1) = experiment;
end
si.Experiments = experiments;

if nargout == 0
    sdotool(si);
end
end
