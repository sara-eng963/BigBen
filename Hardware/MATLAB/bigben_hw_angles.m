function x = bigben_hw_angles(armCounts, pendCounts, cfg)
%BIGBEN_HW_ANGLES Raw encoder counts -> model coordinates [theta0; theta1] in rad.
% Zero at power-up: arm centred, pendulum hanging. theta1 = 0 is upright, so a
% hanging pendulum reads +/-pi. theta1 is NOT wrapped here (keep it continuous
% for differentiation); wrap with atan2(sin(.),cos(.)) for display and control.
% The pendulum sign follows the identification data README: the model's
% pendulum angle is opposite in sign to the raw encoder counts.
x = [ cfg.armSign * armCounts * 2*pi/cfg.armCpr;
      pi - cfg.pendSign * pendCounts * 2*pi/cfg.pendCpr ];
end
