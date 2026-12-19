function S = design_swingup()
%DESIGN_SWINGUP Final energy swing-up and hybrid-supervisor parameters (single source of truth).
% The Stateflow supervisor in the simulation (Modeling/build_supervisor.m) and the one on the ESP32
% (Hardware/build_bigben_esp32.m, table in Hardware/MATLAB/bigben_esp32_params.m) both read these
% numbers, so the simulation and the hardware run the same logic with the same values.
%
% Units: SI, angles in rad, volts at the motor. alpha = theta1 - upright: 0 upright, +-pi hanging.
%
% Swing-up law (Astrom and Furuta, 2000), the same law as the senior project:
%   Vm = SU_K*(Etarget - E)*w1*cos(alpha) - SU_Kp_arm*theta0 - SU_Kd_arm*w0,
%   E  = 0.5*Jp*w1^2 + m*g*l*(1 + cos(alpha)).
% The hand-over to the balance controller needs |alpha| <= SU_captureAngle and |w1| <= SU_captureSpeed.
% Hardware-tuned values: SU_K = -150 (best of -100 / -150 / -200 on the real rig) and an upright energy
% 10 % above 2*m*g*l (the measured m*g*l is about 10 % above the identified one).
fit = furuta_parameters();

S.SU_Jp        = fit.J1r + fit.m1*fit.l1^2;   % pendulum inertia about its pivot
S.SU_mgl       = fit.m1*fit.g*fit.l1;
S.energyScale  = 1.10;                         % measured upright energy / identified 2*m*g*l
S.SU_Etarget   = S.energyScale*2*S.SU_mgl;
S.SU_K         = -150;                         % energy-pump gain, V per (J*rad/s)
S.SU_Kp_arm    = 0;                            % arm centring during swing-up (off: follows the senior)
S.SU_Kd_arm    = 0;
S.SU_captureAngle = deg2rad(15);
S.SU_captureSpeed = 7;                         % rad/s
S.SU_exitAngle    = deg2rad(25);               % hysteresis: back to swing-up beyond this

S.HW_Vmax      = 10;                           % swing-up voltage cap (L298N on a 12 V supply)
S.HW_VmaxStab  = 10;                           % balance voltage cap
S.HW_kickV     = 5.7;                          % one-shot start kick at the bottom, 0.3 s
S.HW_kickT     = 0.3;
S.HW_recW1     = 25;                           % RECOVERY: pendulum speed limit, rad/s
S.HW_recExitW1 = 6;
S.HW_recAlpha  = deg2rad(110);
S.HW_swingTimeout = 10;                        % s of swing-up before RECOVERY
S.HW_brake     = 6;                            % arm brake voltage in SAFE STOP / RECOVERY
S.HW_armSoft   = deg2rad(145);                 % arm soft limit -> ARM_RETURN
S.HW_armHard   = deg2rad(175);                 % arm hard limit -> latching SAFE STOP
S.HW_recKp     = 3;                            % ARM_RETURN: V per rad
S.HW_recKd     = 0.6;                          % ARM_RETURN: V per rad/s
S.HW_recVmax   = 5;
S.HW_recArmDone = deg2rad(60);                 % ARM_RETURN ends below this arm angle
S.HW_maxRun    = 30;                           % s, run limit (chip maximum)
S.HW_Ts        = 0.001;                        % s, controller step (same on the ESP32)

% Struct read by swingup_controller.m (standalone swing-up, selector mode 5)
S.swingup = struct('m1', fit.m1, 'l1', fit.l1, 'J1r', fit.J1r, 'g', fit.g, 'Jp', S.SU_Jp, ...
    'Etarget', S.SU_Etarget, 'K_SU', S.SU_K, 'Vmax', S.HW_Vmax);

S.SU_stabController = 3;                       % 1 = PID, 2 = pole placement, 3 = LQR
end
