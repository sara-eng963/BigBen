function p = bigben_coupled_parameters()
% Initial guesses in SI units. These are not identified coupled values.
p.J0 = 0.0049842;
p.b0 = 0.0082652;
p.Fc0 = 0.14763;
p.Rm = 3.711;
p.Kt = 0.45837;
p.Ke = 0.39589;
p.m1 = 0.0248;
p.L0 = 0.0768;
p.l1 = 0.031;
p.g = 9.81;
p.J1r = 6.4395e-5 - p.m1*p.l1^2;
p.J1t = p.J1r;
p.J1a = 0;
p.b1 = 1.3008e-5;
p.Fc1 = 1.7515e-4;
p.eps0 = 0.05;
p.eps1 = 0.05;
end
