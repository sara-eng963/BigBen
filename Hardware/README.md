# BigBen hardware integration (PC-in-the-loop)

ESP32 = I/O only (encoders, L298N, safety). The controller runs on the PC: Simulink `BigBen_HIL` with a Stateflow supervisor (swing-up / stabilisation / safe stop). Nothing under `Plant`, `Control`, `Modeling` or `start_bigben.m` was changed; the team's gains and swing-up parameters are read from `start_bigben` at run time.

## Files
| File | Purpose |
|---|---|
| `Esp32_Code/Esp32_Code.ino` | firmware v1: 100 Hz telemetry over USB (460800 baud), watchdog (50 ms), arm limit fault (120 deg), `MAX_V` = 12 |
| `MATLAB/bigben_hil_run.m` | run `BigBen_HIL` (`bigben_hil_run("lqr", enable=true, ...)`); dry run by default |
| `MATLAB/BigBenHardware.m` | MATLAB System block: serial I/O, angle/velocity conversion, CSV log in `Logs/` |
| `MATLAB/bigben_dashboard.m` | live plots + 2-D digital twin driven by the same measurements |
| `MATLAB/bigben_hil_tune.m` | back-to-back hand-catch / swing-up trials with automatic scoring |
| `MATLAB/bigben_hw_turncheck.m`, `bigben_hw_monitor.m`, `bigben_hw_pulse.m` | read-only encoder checks, monitor, open-loop pulse |
| `build_bigben_hil.m` | regenerates `BigBen_HIL.slx` (delete the old file first) |
| `Logs/` | every hardware run (CSV: time, theta0, omega0, alpha, omega1, u, appliedV, mode, enabled, fault, skipped) |

State order and units follow the project: `[theta0; dtheta0; theta1; dtheta1]`, SI, `alpha = 0` upright. Encoders: arm 1480 counts/rev, pendulum 2400 counts/rev (verified by a one-circle test).

## Safety
Motor power on a switch; ESP32 watchdog stops the motor if the PC stops sending; supervisor goes to SAFE_STOP at the arm soft limit (default 100 deg); firmware fault at 120 deg. Never start a motor run without a person on the 12 V switch.

## Findings the controller designers should know
1. **Linearised pendulum is far too stable.** `start_bigben` linearises Fc1/eps (Coulomb friction smoothing) into a viscous term of about 55 1/s, so the design model has its unstable pole at +2.07 rad/s. Without that term it is +10.6 rad/s (physics: sqrt(m g l / J) = 10.8). The real rig behaves like the second one. Gains designed on the first (LQR x0.6, PP, PID) rarely hold with a hand-catch (LQR x0.6 held once for 12.8 s; PP x0.6/0.7 and PID x0.6 never held more than 2.3 s).
2. **Arm needs integral action.** A 1-2 deg error in the upright angle moves the arm's equilibrium by tens of degrees when K_theta0 is small relative to K_alpha. Adding the arm integrator (chart gain K5) fixed the arm creeping off.
3. **Actuator below about 3 V is weak** (stiction + L298N drop; best fit V_eff = 1.18 (|V| - 0.96)). Above 5 V the identified model matches the data.

## Best hardware-tuned stabiliser (hand-catch)
`K = [-3.2962 -2.3628 -49.1139 -4.4772 1.3274]` (LQR with arm integral on the model of finding 1, Q = diag(10, 2, 100, 1) + integral weight 3, R = 1, 100 Hz), friction compensation x0.5, cap 5 V:
`bigben_hil_run("lqr", enable=true, gains=[-3.2962 -2.3628 -49.1139 -4.4772 1.3274], fricScale=0.5, vmax=5, stopTime=12)`
It held to the end of a 12 s run in 3 of 3 trials (pendulum about +/-5 deg rms, arm wanders). The team's LQR x0.6 held to the end in 0 of 7 valid trials in the same procedure.

## Swing-up status
The energy law reaches the capture window from rest on hardware, but the hand-off to the stabiliser is not reliable and 12 V is not safe with the current brake. Best partial result: 8 V cap, `SU_K = -60`, arm centring 20, 70 deg soft limit, one 2.5 s hold in 3 trials. Needs a new, arm-range-aware swing-up law.
