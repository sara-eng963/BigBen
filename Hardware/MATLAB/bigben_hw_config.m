function cfg = bigben_hw_config()
%BIGBEN_HW_CONFIG Hardware constants. Must match the ESP32 firmware and the
% working parameter-estimation logger (BigBen_coupled_acquisition). Edit here only.

% Serial link to the ESP32 I/O firmware
cfg.baud     = 460800;
cfg.Ts       = 0.01;      % s, telemetry period (100 Hz). MUST equal SAMPLE_US in the firmware.
                          % 200 Hz did not fit: the MATLAB loop needs about 5-8 ms per step.

% Encoders (from the working logger)
cfg.armCpr   = 1500;      % arm counts per revolution (new motor; was 1480)
cfg.pendCpr  = 600*4;     % pendulum: 600 PPR x4 quadrature = 2400 counts/rev
cfg.armSign  = 1;         % model theta0 = armSign * raw  (ARM_SIGN in the logger)
cfg.pendSign = 1;         % PEND_SIGN in the logger; model theta1 = pi - pendSign*raw

% Motor drive (from the logger and firmware)
cfg.supplyV  = 12;        % V, 100 % duty (SUPPLY_V). Measure the real supply.
cfg.maxV     = 5;         % V, firmware voltage limit (MAX_V)

% Velocity estimate (hardware tuning knob, not a model parameter)
cfg.velTau   = 0.015;     % s, first-order low-pass on differenced angle
end
