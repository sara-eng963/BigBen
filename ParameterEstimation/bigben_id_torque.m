function [tau0,tau1,tauMotor] = bigben_id_torque(V,w0,w1,params,motor)
% Shaft torque and passive Coulomb friction. SI units.
% Built-in revolute damping supplies -b*w separately.
% This function is for the identification harness; do not subtract b*w again.
assert(motor.Rm>0 && motor.N>0 && motor.eta>0 && motor.eta<=1);
assert(params.eps0>0 && params.eps1>0 && params.Fc0>=0 && params.Fc1>=0);
tauMotor = motor.eta*motor.N*motor.Kt/motor.Rm .* ...
    (V-motor.Ke*motor.N.*w0);
tau0 = tauMotor-params.Fc0.*tanh(w0./params.eps0);
tau1 = -params.Fc1.*tanh(w1./params.eps1);
end
