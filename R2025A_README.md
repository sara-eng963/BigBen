# BigBen main simulation in MATLAB R2025a

This folder is an isolated R2025a-compatible copy of `origin/main` at
`7c95a1c`. The clean Ahmed checkout and the original Yousef work are separate.

In MATLAB R2025a, set Current Folder to this directory and run:

```matlab
open_bigben_r2025a
```

This runs `start_bigben` and opens `BigBen_Hybrid`. For upright controller
tests, use `bigBenReleaseDeg = 5` and open `BigBen_Controller_Test`.

The 17 accepted values are in
`Modeling/Analytical (lagrangian)/furuta_parameters.m`. `start_bigben`
loads them as `fit`; the motor, Simscape inertias, geometry, joint damping,
friction and swing-up energy reference that structure. The direct-drive
CAD and URDF are from `main`. Editing only the URDF does not change the
imported Simscape plant.

The R2025a conversion was checked by loading the hybrid model and running
a 0.1-second Simscape simulation. This is a compatibility check, not proof
that swing-up or balance is tuned for hardware. In this R2025a copy, the
PID subsystem's Stateflow angle wrapper was replaced with an equivalent
Simulink `atan2(sin(u),cos(u))` block so it remains a subsystem reference.

For a measured-data plant comparison in the Simulink Parameter Estimator,
run `open_bigben_plant_estimator` and see `PlantValidation/README.md`.

The shared `Electromechanical` subsystem in this copy has an explicit
zero-voltage coast switch to match the coupled ID pulse recordings. It
returns zero motor torque only at zero commanded voltage; the identified
back-EMF motor relation still applies at nonzero voltage. The saved
`linsys2.mat` and controller gains predate this change. Re-linearize and
retune before evaluating LQR or hybrid swing-up with this motor model.

For a stationary 180-degree hanging start, run `open_bigben_hybrid_kick`.
This opens a separate `BigBen_Hybrid_Kick.slx` with a +/-5.7 V Stateflow
kick in SWING_UP when `abs(dtheta1)<0.15` and `abs(theta1)>2.5`. The kick
sign is opposite the arm angle; at exactly zero arm angle it starts
positive. The opener sets the supplied swing-up starting values and a
10 V limit, but retains the existing four-state simulation LQR after
capture. It does not implement the teammate's five-state balance law,
velocity filter, recovery state, or hardware safe stop. A 0.2-second
R2025a smoke test from 180 degrees produced nonzero voltage and arm motion;
no full swing-up or capture result has been established for this copy.
