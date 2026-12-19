% Open measured-versus-Simscape comparison in Parameter Estimator.
% Run this from the BigBen-Main-R2025a folder in MATLAB R2025a.
start_bigben
bigBenReleaseDeg = 180; % Measured pulse files start hanging at zero.
addpath(fullfile(bigBenRoot,'PlantValidation'));
si = prepare_bigben_plant_estimator();
open_system('BigBen_Simscape_Pulse_ID');
sdotool(si);
