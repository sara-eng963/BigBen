function data = load_bigben_coupled_data()
% Read corrected CSV files without modifying samples or timestamps.
root = fullfile(fileparts(mfilename('fullpath')),'data');
groups = {'estimation','validation'};
names = {{'test_3V','test_neg3V','test_5V','test_neg5V','test_8V'}, ...
         {'test_4V','test_neg4V'}};
data = struct();
for groupIndex = 1:2
    for trialIndex = 1:numel(names{groupIndex})
        name = names{groupIndex}{trialIndex};
        file = fullfile(root,groups{groupIndex},[name '.csv']);
        T = readtable(file);
        expected = {'time','input','arm_position','arm_velocity', ...
                    'pendulum_position','pendulum_velocity'};
        assert(isequal(T.Properties.VariableNames,expected), ...
            'Unexpected CSV columns in %s',file);
        assert(height(T)==701 && all(diff(T.time)>0), ...
            'Unexpected timestamps in %s',file);
        trial = struct();
        for column = 2:numel(expected)
            signal = expected{column};
            trial.(signal) = timeseries(T.(signal),T.time);
        end
        trial.input.DataInfo.Interpolation = tsdata.interpolation('zoh');
        trial.time = T.time;
        data.(name) = trial;
    end
end
end
