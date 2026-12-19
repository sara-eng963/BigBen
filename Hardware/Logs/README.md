# Hardware evidence logs (real runs on the rig, 19 December 2026)

CSV columns: `time` s, `theta0` arm rad (0 centred), `w0` rad/s, `alpha` pendulum rad (0 upright, +-pi hanging), `w1` rad/s,
`Vm` motor volts, `mode` (0 wait, 1 swing-up, 2 stabilisation, 3 safe stop, 4 recovery, 5 arm return), `armed`, `seq`. 1 kHz.
All runs: ESP32 on-chip controller (Stateflow supervisor + control law), new motor, 12 V supply, 10 V cap.
Score any log with `Control/bigben_metrics.m`; `Control/compare_sim_hardware.m` overlays one run per controller on the simulation.
During the three final batches the pendulum was **pushed by hand while upright** (the rubric's repeatable-push test); the
captures counted below include re-catches after those pushes and after arm-return events.

## Final batches: the design gains of `Control/design_controllers.m`, unchanged (30 s runs)
| Controller | Gains `[K1..K5]` | Logs (in order) | Longest hold per run, s |
| --- | --- | --- | --- |
| LQR (Q = diag[1 .04 10 .1], R = 1) | -1.000 -1.219 -28.518 -2.629 0 | `070111_614` `070153_841` `070230_751` `070306_822` `070342_867` `070419_017` | 4.5, 10.2, 4.4, **16.2**, 12.0, 1.9 |
| Pole placement (Ts 2 s, zeta 0.5, poles -12, -20) | -1.542 -1.040 -27.482 -2.491 0 | `072903_788` `072945_939` `073018_027` `073054_040` `073131_731` `073149_239` | **28.4**, 22.6, 11.9, 28.4, 9.8, 6.7 |
| PID, arm-integral (targets -2+-3.46i, -12, -20, -2) | -2.724 -1.375 -32.464 -2.959 +3.084 | `073251_814` `073333_968` `073410_211` `073446_231` `073509_176` `073527_150` | 27.5, 28.5, 15.7, 5.8, 4.8, **28.4** |

(file names are `esp32_20261219_<time>.csv`). All three controllers balance on the real hardware, so the "at least 2 of 3" item is met with three.
Selected for the sim-versus-hardware figures (`evidence.mat`): LQR `070306_822`, PP `072903_788`, PID `073527_150`.

Honest reading of the numbers:
- A "hold" ends when the pendulum falls, the arm reaches its 145 deg soft limit (ARM RETURN, then swing-up and capture again) or the run ends.
- Pole placement has the lowest effort and steady-state pendulum error (alpha 1.2 deg best run, almost no saturation). PID saturates 19-40 % of the time. LQR drifts the arm to the soft limit most often.
- Arm position is **not** regulated to zero: with Coulomb friction and the L298N dead zone the arm can rest off-centre (for example PP at 100 deg with the motor holding 1.3 V), with the pendulum standing still. The PID integral term did not remove it in these runs (arm steady-state error 43 deg best run); this is reported as a limitation.
- Four runs ended in the PC abort (|theta0| > 170 deg); in each of them the chip had already latched SAFE STOP at its own 175 deg limit.

## Earlier development runs (hand-tuned stabiliser and swing-up, before the design-gain batches)
`045239_734`, `045739_257`, `045821_918`, `045925_464`, `050215_131`, `050710_605`, `050726_465`: swing-up trials (energy law, start kick,
ARM RETURN firmware). `050710_605` is the 11 s run with three re-catches. Kept as the record of how the swing-up values in
`Control/design_swingup.m` were found.

## Not kept
A first pole-placement batch with more aggressive poles (Ts 3 s, -15 / -60) saturated the motor 24-73 % of the time and held at most 2.7 s;
that is why the final pole placement uses Ts 2 s and poles -12 / -20. About 140 other trial logs were archived outside the repository.

Repeat the batches with `bigben_run_test("LQR", 6)` (hand on the 12 V switch), or run a single controller from the dashboard.

## Dashboard runs (started from `BigBenDashboard`, 19 December 2026, 08:02 to 08:23)
`080255_216`, `081717_396`, `082136_578`, `082152_058`, `082216_316`, `082252_938`: runs started with START in the dashboard, switching between
controllers and starting again. Longest holds 14.2, 10.8, 6.1, 8.0, 8.4 and 1.9 s. These files were written before the dashboard put the controller name
in the file name, so the controller of each is not recorded; logs from now on end in `_lqr`, `_pp` or `_pid`.
