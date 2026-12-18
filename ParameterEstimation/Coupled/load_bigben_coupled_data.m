function [u,arm_pos,arm_vel,pend_pos,pend_vel] = load_bigben_coupled_data(file)
% Read one cleaned CSV from the coupled logger. Use each as a separate
% experiment in Simulink Parameter Estimator. No filtering or resampling.
T = readtable(file);
required = {'time','input','arm_position','arm_velocity',...
            'pendulum_position','pendulum_velocity'};
assert(all(ismember(required,T.Properties.VariableNames)),...
    'CSV is missing a required column.');
values = T{:,required};
assert(size(values,1) >= 2 && all(isfinite(values(:))) && ...
    all(diff(T.time)>0),'Invalid or non-increasing sample times.');
t = T.time - T.time(1);
u = setinterpmethod(timeseries(T.input,t),'zoh');
arm_pos = timeseries(T.arm_position,t);
arm_vel = timeseries(T.arm_velocity,t);
pend_pos = timeseries(T.pendulum_position,t);
pend_vel = timeseries(T.pendulum_velocity,t);
end
