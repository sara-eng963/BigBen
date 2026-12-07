function [params,motor] = bigben_parameters()
% Nominal CAD values; zero friction is a baseline, NOT an estimate.
% Tensors are at the COM, in the original URDF link frames.
params.m0 = 0.244661712874135;
params.m1 = 0.00623894201938813;
params.com0 = [1.08238645446512e-6 0.000766710874388177 0.072190292932981];
params.com1 = [0.0233697337889704 3.37952244859885e-5 0.0279255943312069];
params.I0 = [0.000323837294512668 0.000337050072511274 0.000108195324444289];
params.I1 = [4.05859038751154e-7 5.87818865360942e-6 5.57540989191825e-6];
% Simscape products order: Iyz, Izx, Ixy, matching existing import.
params.P0 = [4.04515837786719e-7 -1.14052093536268e-8 -2.13095419861229e-10];
params.P1 = [6.49246725990351e-15 -5.04481229265661e-7 1.44466598798118e-10];
params.pivot1 = [0 0.0247 0.093];
params.b0 = 0; params.b1 = 0;
params.Fc0 = 0; params.Fc1 = 0;
params.eps0 = 0.05; params.eps1 = 0.05; % rad/s, numerical smoothing only
params.Jref = 0; % additional shaft inertia; avoid double counting CAD
motor.Rm = 8; motor.Kt = 0.05; motor.Ke = 0.05;
motor.N = 1; motor.eta = 1; % placeholders, not verified
end
