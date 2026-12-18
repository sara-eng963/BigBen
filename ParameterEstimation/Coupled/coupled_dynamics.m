function [dd0,dd1] = coupled_dynamics(V,theta1,w0,w1,...
    J0,J1r,J1t,J1a,m1,L0,l1,g,Kt,Ke,Rm,b0,Fc0,b1,Fc1,eps0,eps1)
%#codegen
% Mechanical equations from BigBen commit 56f398d,
% Modeling/Analytical (lagrangian)/run_full_nonlinear_model.m.
% Internal pendulum angle: upright=0, hanging=pi.
% J0 excludes pendulum; J1r, J1t, J1a are COM inertias.

s = sin(theta1);
c = cos(theta1);

D = J1r + m1*l1^2;
B = m1*L0*l1;
delta = m1*l1^2 + J1t - J1a;
A = J0 + m1*L0^2 + (m1*l1^2 + J1t)*s^2 + J1a*c^2;

M = [A, B*c; B*c, D];

C = [2*delta*s*c*w0*w1 - B*s*w1^2;
     -delta*s*c*w0^2];

G = [0; -m1*g*l1*s];

% Bounded linear approximation to sign only near zero speed.
% This avoids a discontinuity at rest. Not a separate static-friction model.
F = [b0*w0 + Fc0*max(-1,min(1,w0/eps0));
     b1*w1 + Fc1*max(-1,min(1,w1/eps1))];

% Logger sets voltage to zero during disabled/coast periods.
% Confirm ENA=0 is truly coast on hardware before accepting parameters.
if V == 0
    tau = 0;
else
    tau = (Kt/Rm)*(V - Ke*w0);
end

acc = M \ ([tau;0] - C - G - F);
dd0 = acc(1);
dd1 = acc(2);
end
