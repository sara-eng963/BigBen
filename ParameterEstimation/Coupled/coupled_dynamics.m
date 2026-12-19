function [dd0,dd1] = coupled_dynamics(V,theta1,w0,w1,J0,b0,Fc0,Rm,Kt,Ke,m1,L0,l1,g,J1r,J1t,J1a,b1,Fc1,eps0,eps1)
% Full nonlinear Furuta equations from Modeling/Analytical (lagrangian).
s = sin(theta1);
c = cos(theta1);
D = J1r + m1*l1^2;
B = m1*L0*l1;
delta = m1*l1^2 + J1t - J1a;
A = J0 + m1*L0^2 + (m1*l1^2 + J1t)*s^2 + J1a*c^2;
M = [A B*c; B*c D];
C = [2*delta*s*c*w0*w1 - B*s*w1^2; -delta*s*c*w0^2];
G = [0; -m1*g*l1*s];
F0 = b0*w0 + Fc0*max(-1,min(1,w0/eps0));
F1 = b1*w1 + Fc1*max(-1,min(1,w1/eps1));
if V == 0
    tauMotor = 0;
else
    tauMotor = (Kt/Rm)*(V - Ke*w0);
end
qdd = M \ ([tauMotor;0] - C - G - [F0;F1]);
dd0 = qdd(1);
dd1 = qdd(2);
end
