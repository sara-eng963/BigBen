# Hardware: ESP32 on-chip controller

The controller (Stateflow supervisor + PID / pole placement / LQR laws) runs **on the ESP32** at a 1 ms fixed step. MATLAB
only monitors, logs, uploads the chosen gains and sends start / stop (dashboard: `start_bigben dashboard`).

| Item | Value |
| --- | --- |
| Board / driver / motor | ESP32-WROOM (COM port), L298N H-bridge, 12 V DC motor (new motor), 12 V rocker switch = e-stop |
| Encoders | arm 1500 counts/rev on pins 26/27; pendulum 2400 counts/rev on pins 34/35 |
| Motor drive | ENA/PWM pin 23 (8 bit, 1 kHz), IN1 pin 33, IN2 pin 25, duty = |V|/12 |
| Link | USB serial 921600 baud, 27-byte telemetry frames at 1 kHz, commands `G` (go), `!` (stop, latched), `S` (set parameter) |
| Limits | 10 V cap, arm soft limit 145 deg (ARM RETURN), hard limit 175 deg (SAFE STOP), PC abort 170 deg, run limit 30 s |

Files: `build_bigben_esp32.m` builds `BigBen_ESP32.slx` and the firmware (`build_bigben_esp32(Ts=0.001, tau=0.001, overwrite=true)`
compiles; upload needs the Arduino/ESP32 support package and an explicit go-ahead); `MATLAB/bigben_esp32_params.m` is the table of
tunable parameters with their clamps (defaults come from `Control/design_swingup.m`); `MATLAB/bigben_link.m` is the serial link;
`MATLAB/bigben_esp32_bridge.m` runs scripted trials for batches; `Logs/` holds evidence logs.

Procedure for a run: motor power on with a hand on the switch, pendulum hanging still, Connect (resets the chip, which re-zeros
the encoders and arms itself), choose the controller, START. Opening the serial port always resets the chip, so every run starts
from the hanging position. Angle origins: theta0 = 0 arm centred, alpha = theta1 = 0 upright (+-pi hanging); the arm sign was
verified against the model.
