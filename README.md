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
| `Modeling/build_supervisor.m`, `organise_model.m`, `validate_plant.m`, `validate_new_motor.m` | rebuild the supervisor chart reproducibly; name and label the model areas; validation: Simscape vs analytical, and the new-motor model vs the held-out experiments |
| `Control/design_controllers.m` | the ONE design script: stability analysis, LQR, pole placement, PID, closed-loop checks |
| `Control/design_swingup.m` | the ONE source of the swing-up and supervisor values (simulation and ESP32 both read it) |
| `Control/swingup_controller.m`, `bigben_metrics.m`, `run_simulations.m`, `check_specs.m`, `analyze_disturbances.m`, `compare_sim_hardware.m` | swing-up law; metrics (settling, rise, overshoot, IAE/ISE/ITAE, effort, disturbance); simulation campaign; simulation vs hardware: one clear swing-up + balance figure per controller and hold statistics of all runs (`Results/sim_vs_hw/`) |
| `Hardware/build_bigben_esp32.m`, `BigBen_ESP32.slx` | builds the on-chip controller (Stateflow + control laws) for the ESP32 |
| `Hardware/MATLAB/BigBenDashboard.m`, `bigben_link.m` | dashboard + twin; serial link (telemetry, parameters, start/stop) |
| `Hardware/MATLAB/bigben_esp32_params.m`, `bigben_esp32_bridge.m`, `bigben_run_test.m` | tunable-parameter table of the chip (with its limits); scripted single trial; repeat-run batches per controller |
| `Hardware/Logs/` | evidence logs of real runs, indexed in `Hardware/Logs/README.md` |
| `ParameterEstimation/` | identification method scripts; `NewMotor/` = the new-motor experiments |
| `CAD/Direct_Drive`, `CAD/Electrical`, `CAD/Mechanical`, `URDF/BigBen/` | the built rig (direct-drive assembly), its parts, and the URDF + meshes used by the simulation and the 3-D twin |
| `Results/` | generated figures and metrics tables for the report |
| `Report/` | the technical report (Word and PDF) |
| `Resources/References.md` | sources |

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

## Specifications, validation and disturbance results (all generated by scripts)
**Specifications** (our own, `Control/check_specs.m` -> `Results/specs.csv`; the course gives none, so they are stated here):
S1 linear model, 5 deg release: settles within 2.5 s, peak voltage below 5 V, arm excursion below 30 deg.
S2 nonlinear Simscape model with friction: pendulum stays inside +-10 deg after a 5 deg release and recovers from a 10 deg disturbance (a 2 deg band is not claimed: a friction limit cycle of a few degrees remains).
S3 hardware: a hold of at least 10 s with |alpha| below 10 deg for 95 % of it, in at least one of the six runs.

| Controller | S1 linear settling / peak V | S2 max alpha in simulation | S3 hardware (best run, hold, % below 10 deg) | S1 / S2 / S3 |
| --- | --- | --- | --- | --- |
| LQR | 1.30 s / 2.49 V | 5.2 deg | 16.2 s, 99.5 % | met / met / met |
| Pole placement | 1.47 s / 2.40 V | 8.3 deg | 28.4 s, 99.6 % | met / met / met |
| PID | 2.06 s / 2.83 V | 10.0 deg | 28.5 s, 89.9 % | met / met / **not met** (oscillates more) |

**Model validation.** `Modeling/validate_plant.m`: Simscape vs the analytical equations, 0.00 deg RMS (open loop, hanging and upright). `Modeling/validate_new_motor.m`
(`Results/validation/new_motor_heldout.png`): the analytical model driven by the recorded voltage of the held-out +-7 V experiments of the new motor. The pendulum
swing matches in frequency, phase and decay (first swing peak +14 % / +28 % too large in the model); the arm matches while powered and then
coasts to about 83 % of the measured angle, so the friction in the model is slightly too strong. This is why simulation and hardware differ in arm drift.

**Disturbances on hardware.** `Control/analyze_disturbances.m` -> `Results/disturbance/`. The hand pushes during the batches were not time-stamped, so the table
scores every excursion of the pendulum above 7 deg inside a hold (a push or the controller's own swing): LQR 29 events, 11 followed by a calm 0.5 s (below 3 deg); PP 37 events, 22; PID 53 events, 25.
Median recovery 1.1 s (LQR, PP) and 6.9 s (PID). This is a strict measure, because the small limit cycle often keeps |alpha| above 3 deg. A dedicated, repeatable push test
(a fixed push, repeated) is still to be recorded for the report.

## Rubric map (Grading Rubrick.pdf) and honest status
| Rubric item | Where it is | Status |
| --- | --- | --- |
| Pendulum model (Simscape + analytical) | `Modeling/BigBen_Hybrid.slx` (Simscape Multibody from the URDF/CAD), `Modeling/Analytical (lagrangian)/` | done, with the new-motor parameters |
| Open-loop validation | `Modeling/validate_plant.m`, `validate_new_motor.m` -> `Results/validation/` | done: Simscape vs analytical 0.00 deg RMS; new-motor model vs held-out experiments (see above) |
| Stability analysis | `Control/design_controllers.m` (prints eigenvalues, `ctrb`, `obsv`) | done: unstable pole +10.87 rad/s, rank 4 / 4 |
| Three controller designs with simulation | `Control/design_controllers.m`, `Control/run_simulations.m` -> `Results/simulation/` | done: LQR, PP, PID, closed-loop poles justified, all three hold in simulation |
| Model organisation | named subsystems and labelled areas (`Modeling/organise_model.m`), header note, history in git | done |
| Hardware: build quality and safety | `CAD/`, `Hardware/README.md` (wiring, pins), soft limit 145 deg, hard limit 175 deg, 12 V e-stop switch | physical build is judged by the TA; the safety logic is in the chip and the dashboard |
| Real-time HIL, at least 2 of 3 controllers | `Hardware/Logs/README.md` (18 logs, three batches of 6) | done with all three: PP best hold 28.4 s, PID 28.5 s, LQR 16.2 s. Arm is not centred, see below |
| Swing-up on hardware | same logs, `mode` 1 -> 2; `Control/design_swingup.m` | done; the catch works but sometimes needs re-catches after arm-return |
| Dashboard (theta1, theta0, u, hybrid state) | `Hardware/MATLAB/BigBenDashboard.m` (`start_bigben dashboard`) | done; live-tested with the hardware by the team in connect/hand-move mode, full START from the dashboard not yet recorded |
| Robustness to a manual push | `Results/disturbance/` from the pushed batches | pushes were done but not time-stamped; recovery statistics are in the table above; a dedicated repeatable push test is still to be recorded |
| Digital twin: animated, synchronised, embedded | 3-D twin in the same window (URDF meshes), driven by the same telemetry; *Replay* for the video | done; the team confirmed it follows the pendulum by hand |
| Report: notation, references, contribution log | `Report/BigBen_Final_Technical_Report.docx` / `.pdf` (section 12 references, section 11 contribution log) | done; three photo slots (prototype, schematic, live dashboard beside the rig) are for the team to fill |
| Report: modelling, design, hybrid, metrics, sim vs experiment | `Report/`, `Results/simulation/metrics.csv`, `Results/sim_vs_hw/` (closest run to the simulation per controller, plus all-run statistics), `Results/report/` (pole plots, loop margins, state diagram, CAD render, Q sensitivity; `Control/report_figures.m`) | done; loop margins (gain, phase, delay) are in `design_controllers.m` and report Table 5.3 |
| Video, oral discussion | n/a | outside the repo |

**Limitations stated openly (put them in the report):** (1) the arm drifts and can rest off-centre on hardware, because of Coulomb
friction and the driver dead zone and because LQR/PP have no integral action; the simulation shows the same small limit cycle.
(2) Hardware holds vary a lot from run to run (2 to 28 s), while the simulation (20 s swing-up runs, no noise or dead zone) gives one repeatable hold. (3) `ParameterEstimation/NewMotor/` holds the new-motor coupled experiments (data); the estimation scripts in `Coupled/` are the earlier method code.
(4) `bigben_run_test.m` was
written from the batch script that produced the logs and has not itself been re-run on the rig.

## Git
Work is on branch `hardware/hamza-integration`. Version the models, scripts, meshes and the evidence logs together.
