% Open R2025a Parameter Estimator ready to fit the Simscape plant.
% This opens the app but does not start optimization or a simulation.
start_bigben
bigBenReleaseDeg = 180;
addpath(fullfile(bigBenRoot,'PlantValidation'));
si = prepare_bigben_plant_estimation();
open_system('BigBen_Simscape_Pulse_Coast_ID');
sdotool(si);
