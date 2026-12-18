% Run this script before opening Simulink Parameter Estimator.
% Each trial gets its own five timeseries in the base workspace.
bigben_trials = load_bigben_coupled_data();
trial_names = fieldnames(bigben_trials);
signal_names = {'input','arm_position','arm_velocity', ...
                'pendulum_position','pendulum_velocity'};
for k = 1:numel(trial_names)
    trial_name = trial_names{k};
    short_name = erase(trial_name,'test_');
    if any(strcmp(short_name,{'3V','neg3V','5V','neg5V','8V'}))
        prefix = ['est_' short_name];
    else
        prefix = ['val_' short_name];
    end
    for j = 1:numel(signal_names)
        signal_name = signal_names{j};
        assignin('base',[prefix '_' signal_name], ...
            bigben_trials.(trial_name).(signal_name));
    end
end
