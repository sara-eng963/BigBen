function p = bigben_coupled_parameters()
% Initial estimates, SI units. Not yet validated on coupled hardware.
p.J0 = 0.0049842;  % effective arm/drivetrain, pendulum removed
p.m1 = 0.0248;
p.L0 = 0.0768;     % base axis to pendulum hinge; confirm on real mechanism
p.l1 = 0.031;      % hinge to pendulum COM
p.J1r = 6.4395e-5 - p.m1*p.l1^2; % COM, not hinge inertia
p.J1t = p.J1r;     % approximate transverse symmetry
p.J1a = 0;         % neglected longitudinal inertia
p.g = 9.81;
p.Rm = 3.711;
p.Kt = 0.45837;    % assumed, may later be estimated independently
p.Ke = 0.39589;
p.b0 = 0.0082652;
p.Fc0 = 0.14763;
p.b1 = 1.3008e-5;
p.Fc1 = 1.7515e-4;
p.eps0 = 0.05;    % numerical friction smoothing [rad/s], not estimated
p.eps1 = 0.05;
p.theta0_initial = 0;
p.theta1_initial = pi;  % repository: upright=0, downward=pi
p.w0_initial = 0;
p.w1_initial = 0;
end
