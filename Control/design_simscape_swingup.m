
%% BigBen - Energy-Based Swing-Up Controller Design

%% 1. Physical parameters
% Source: URDF/BigBen/urdf/BigBen.urdf
% Link: Pendulum_Link

swingup.m1 = 0.0281833424066141;

comX = -1.01947168590446e-09;
comY = -0.0405752305548605;

swingup.l1 = hypot(comX, comY);

swingup.J1r = 6.44105379057854e-05;
swingup.g = 9.80665;

%% 2. Pendulum pivot inertia

swingup.Jp = swingup.J1r + ...
    swingup.m1 * swingup.l1^2;

%% 3. Target energy

swingup.Etarget = 2 * swingup.m1 * ...
    swingup.g * swingup.l1;

%% 4. Display results

fprintf('\n===== SWING-UP PARAMETERS =====\n');

fprintf('Pendulum mass: %.9f kg\n', swingup.m1);
fprintf('COM distance: %.9f m\n', swingup.l1);
fprintf('COM inertia: %.9e kg.m^2\n', swingup.J1r);
fprintf('Pivot inertia: %.9e kg.m^2\n', swingup.Jp);
fprintf('Target energy: %.9f J\n', swingup.Etarget);

%% 5. Preliminary controller tuning

swingup.K_SU = -120;
swingup.Vmax = 12;

SU_Jp = swingup.Jp;
SU_mgl = swingup.m1*swingup.g*swingup.l1;
SU_Etarget = swingup.Etarget;
SU_K = swingup.K_SU;
SU_Vmax = swingup.Vmax;

SU_captureAngle = deg2rad(15);
SU_captureSpeed = 7;
SU_exitAngle = deg2rad(25);

SU_swingVmax = 12;

SU_stabController = 3; % 1=PID, 2=PP, 3=LQR

%% 6. Rotary arm centering and damping

SU_Kp_arm = 0.5;
SU_Kd_arm = 0.1;