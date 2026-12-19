# BigBen: Furuta (rotary inverted) pendulum, MCT411 / MCT413s / MCT414, Fall 2026

Energy swing-up and three stabilisers (PID, pole placement, LQR) supervised by a Stateflow hybrid controller, in
simulation (Simscape Multibody) and on real hardware (ESP32 + L298N + two encoders), with a real-time dashboard
and an embedded 3-D digital twin. MATLAB **R2025b** (Simulink, Simscape Multibody, Stateflow, Control System
Toolbox, Symbolic Math Toolbox; Simulink Coder + Embedded Coder + the Arduino/ESP32 support package only to rebuild the firmware).

## Start in one command
In MATLAB, from this folder:

```matlab
start_bigben                 % sets paths, parameters, gains; prints the menu
start_bigben dashboard       % real-time dashboard + 3-D twin (hardware, or "Replay a logged run")
start_bigben simulate        % open the hybrid simulation model BigBen_Hybrid
start_bigben results         % simulate all three controllers, write the metrics table and plots (Results/simulation)
start_bigben verify          % self-check of the whole project
```

**Dashboard, with hardware:** power the motor (12 V switch ON, hand on it, it is the e-stop), let the pendulum hang
still, press *Connect* (this resets the ESP32), choose LQR / Pole placement / PID, press *START*. The chip runs the whole
controller; the window shows theta1, theta0, motor voltage, the active hybrid state, live metrics and the twin
driven by the same measurements. *STOP* latches the chip off; a run also ends at the run time or if the arm passes 170 deg.
**Without hardware:** press *Replay a logged run...* and pick a file from `Hardware/Logs/`.

## What is where
| Folder / file | Purpose |
| --- | --- |
| `start_bigben.m`, `verify_bigben.m` | the one entry point, and the self-check |
| `Modeling/Analytical (lagrangian)/` | Euler-Lagrange model (`symbolic_lagrangian.m`), the identified parameters (`furuta_parameters.m`), linearisation, open-loop run |
| `Modeling/BigBen_Hybrid.slx` | the simulation: Simscape plant, electromechanics, PID / PP / LQR subsystems, Stateflow supervisor `Hybrid_Controller`; selector 1 PID, 2 PP, 3 LQR, 4 zero V, 5 swing-up, 6 hybrid (stabiliser chosen by `SU_stabController`) |
| `Modeling/Subsystems/` | plant, electromechanical, and the three controller subsystems |
| `Modeling/build_supervisor.m`, `validate_plant.m` | rebuild the supervisor chart reproducibly; open-loop validation Simscape vs analytical |
| `Control/design_controllers.m` | the ONE design script: stability analysis, LQR, pole placement, PID, closed-loop checks |
| `Control/design_swingup.m` | the ONE source of the swing-up and supervisor values (simulation and ESP32 both read it) |
| `Control/swingup_controller.m`, `bigben_metrics.m`, `run_simulations.m`, `compare_sim_hardware.m` | swing-up law; metrics (settling, rise, overshoot, IAE/ISE/ITAE, effort, disturbance); simulation campaign; simulation vs hardware overlay (`Results/sim_vs_hw/`) |
| `Hardware/build_bigben_esp32.m`, `BigBen_ESP32.slx` | builds the on-chip controller (Stateflow + control laws) for the ESP32 |
| `Hardware/MATLAB/BigBenDashboard.m`, `bigben_link.m` | dashboard + twin; serial link (telemetry, parameters, start/stop) |
| `Hardware/MATLAB/bigben_esp32_params.m`, `bigben_esp32_bridge.m`, `bigben_run_test.m` | tunable-parameter table of the chip (with its limits); scripted single trial; repeat-run batches per controller |
| `Hardware/Logs/` | evidence logs of real runs, indexed in `Hardware/Logs/README.md` |
| `ParameterEstimation/` | identification method scripts; `NewMotor/` = the new-motor experiments |
| `CAD/Direct_Drive`, `CAD/Electrical`, `CAD/Mechanical`, `URDF/BigBen/` | the built rig (direct-drive assembly), its parts, and the URDF + meshes used by the simulation and the 3-D twin |
| `Results/` | generated figures and metrics tables for the report |
| `Resources/References.md` | sources, including the senior project this work follows |

## Conventions
SI units. State `x = [theta0; dtheta0; theta1; dtheta1]` (rad, rad/s): arm angle (0 centred), pendulum angle (0 upright,
+-pi hanging). Control law of every stabiliser: `Vm = -(K1 theta0 + K2 dtheta0 + K3 theta1 + K4 dtheta1 + K5 z)`,
`z_dot = -theta0`, limited to 10 V. Arm 1500 counts/rev, pendulum 2400 counts/rev. ESP32 pins: arm encoder 26/27,
pendulum encoder 34/35, L298N ENA 23, IN1 33, IN2 25.

## Hybrid supervisor (Stateflow, same logic in the simulation and on the chip)
SWING-UP (energy law + start kick) -> capture when |theta1| <= 15 deg and |dtheta1| <= 7 rad/s -> STABILIZATION
(the selected controller) -> back to SWING-UP beyond 25 deg. RECOVERY (motor off, arm braked) after a violent swing.
ARM RETURN drives the arm back toward centre when it passes the 145 deg soft limit, then swing-up resumes.
SAFE STOP latches at the 175 deg hard limit, at the run-time limit, or on the stop command.

## Safety
12 V rocker switch = e-stop. Soft limit 145 deg, hard limit 175 deg, PC abort 170 deg, 10 V cap, the chip clamps every
parameter it receives, run limit 30 s. Never run without a hand on the switch.

## Method and honesty notes
- Plant parameters: the team's identification of the new motor (`furuta_parameters.m`).
- The linearisation does **not** linearise Coulomb friction (a smoothed Fc/eps becomes a fake viscous term of -131 1/s that
  hides the +10.9 rad/s unstable pole and gives unusable gains). Friction and the driver dead zone are disturbances.
- Simulation includes the Coulomb friction, so the arm drifts and the pendulum keeps a small limit cycle; hardware
  behaves similarly. Simulation and hardware are compared with the same `bigben_metrics.m`.
- The swing-up law and the supervisor structure follow the senior project (see `Resources/References.md`).

## Rubric map (Grading Rubrick.pdf) and honest status
| Rubric item | Where it is | Status |
| --- | --- | --- |
| Pendulum model (Simscape + analytical) | `Modeling/BigBen_Hybrid.slx` (Simscape Multibody from the URDF/CAD), `Modeling/Analytical (lagrangian)/` | done, with the new-motor parameters |
| Open-loop validation | `Modeling/validate_plant.m` -> `Results/validation/open_loop_validation.png` | done: Simscape vs analytical, RMS difference 0.00 deg (hanging and upright release) |
| Stability analysis | `Control/design_controllers.m` (prints eigenvalues, `ctrb`, `obsv`) | done: unstable pole +10.87 rad/s, rank 4 / 4 |
| Three controller designs with simulation | `Control/design_controllers.m`, `Control/run_simulations.m` -> `Results/simulation/` | done: LQR, PP, PID, closed-loop poles justified, all three hold in simulation |
| Hardware: build quality and safety | `CAD/`, `Hardware/README.md` (wiring, pins), soft limit 145 deg, hard limit 175 deg, 12 V e-stop switch | physical build is judged by the TA; the safety logic is in the chip and the dashboard |
| Real-time HIL, at least 2 of 3 controllers | `Hardware/Logs/README.md` (18 logs, three batches of 6) | done with all three: PP best hold 28.4 s, PID 28.5 s, LQR 16.2 s. Arm is not centred, see below |
| Swing-up on hardware | same logs, `mode` 1 -> 2; `Control/design_swingup.m` | done; the catch works but sometimes needs re-catches after arm-return |
| Dashboard (theta1, theta0, u, hybrid state) | `Hardware/MATLAB/BigBenDashboard.m` (`start_bigben dashboard`) | done; live-tested with the hardware by the team in connect/hand-move mode, full START from the dashboard not yet recorded |
| Robustness to a manual push | pushes during the final batches, re-captured in the logs | done: pushed by hand during the PP, PID batches |
| Digital twin: animated, synchronised, embedded | 3-D twin in the same window (URDF meshes), driven by the same telemetry; *Replay* for the video | done; the team confirmed it follows the pendulum by hand |
| Report: notation, references, contribution log | `Resources/References.md` | **report text and contribution log are not in this repo**; the senior repo URL in `References.md` is still a placeholder |
| Report: modelling, design, hybrid, metrics, sim vs experiment | `Results/simulation/metrics.csv`, `Results/sim_vs_hw/`, `Modeling/build_supervisor.m` | tables and figures are generated; the text is to be written |
| Video, oral discussion | n/a | outside the repo |

**Limitations stated openly (put them in the report):** (1) the arm drifts and can rest off-centre on hardware, because of Coulomb
friction and the driver dead zone and because LQR/PP have no integral action; the simulation shows the same small limit cycle.
(2) Hardware holds vary a lot from run to run (2 to 28 s), while the simulation (20 s swing-up runs, no noise or dead zone) gives one repeatable hold. (3) `ParameterEstimation/NewMotor/` holds the new-motor coupled experiments (data); the estimation scripts in `Coupled/` are the earlier method code.
(4) `bigben_run_test.m` was
written from the batch script that produced the logs and has not itself been re-run on the rig.

## Git
Work is on branch `hardware/hamza-integration`. Version the models, scripts, meshes and the evidence logs together.
