% Compare the separate zero-voltage-coast model with the pulse recordings.
% Run from the BigBen-Main-R2025a folder in MATLAB R2025a.
start_bigben
bigBenReleaseDeg = 180;
addpath(fullfile(bigBenRoot,'PlantValidation'));
model = 'BigBen_Simscape_Pulse_Coast_ID';
si = prepare_bigben_plant_estimator(model);
open_system(model);
sdotool(si);
