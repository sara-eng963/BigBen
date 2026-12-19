% Open the separate R2025a hybrid with a 180-degree start kick.
% This prepares parameters and opens the model; it does not run a trial.
start_bigben
bigBenReleaseDeg = 180;
SU_K = -100;
SU_Kp_arm = 0;
SU_Kd_arm = 0;
SU_Etarget = 0.0165922;
SU_Vmax = 10;
SU_swingVmax = 10;
SU_stabController = 3; % Existing four-state LQR after capture.
open_system('BigBen_Hybrid_Kick')
