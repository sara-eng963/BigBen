% Open the official Parameter Estimator with the prepared setup.
folder = fileparts(mfilename('fullpath'));
addpath(folder);
load_system(fullfile(folder,'BigBen_Coupled_ID.slx'));
saved = load(fullfile(folder,'BigBen_Coupled_ID_setup.mat'),'si');
sdotool(saved.si);
