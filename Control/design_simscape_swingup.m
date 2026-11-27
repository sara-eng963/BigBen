
%% BigBen - Energy-Based Swing-Up Controller Design

%% 1. Physical parameters
% Source: URDF/BigBen/urdf/BigBen.urdf
% Link: Pendulum_Link

swingup.m1 = 0.00623894201938813;

comX = 0.0233697337889704;
comY = 3.37952244859885e-05;

swingup.l1 = hypot(comX, comY);

swingup.J1r = 5.57540989191825e-06;
swingup.g = 9.81;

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
