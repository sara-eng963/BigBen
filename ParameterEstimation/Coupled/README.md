# BigBen coupled mathematical identification

## Model
Uses the mechanical equations from repository commit 56f398d,
`Modeling/Analytical (lagrangian)/run_full_nonlinear_model.m`, with
voltage input, viscous + Coulomb friction, and disabled-motor coasting.
No CAD or Simscape dependency; do not overwrite the original model.

## Create the model
1. Extract the files into one folder. Set MATLAB Current Folder to it.
2. Run `build_bigben_coupled`. This generates `BigBen_Coupled_ID.slx`.
   The builder refuses to overwrite an existing model.
3. Parameters are stored in the new model workspace. The arm/pendulum
   integrators use zero speed, arm angle zero and pendulum angle pi.
   The pendulum output subtracts pi to match the logger (hanging zero).
4. Check that model and encoder signs agree. In the equations, at hanging
   equilibrium, positive arm acceleration initially produces positive
   pendulum acceleration. Verify against data before fitting.

## Experiments
Collect signed voltage, both angles and both angular velocities at 200 Hz.
Log with both joints stationary and pendulum hanging, 0.1 s baseline,
0.4 s pulse, and 3 s after motor disable. Use 3,-3,5,-5 V for estimation;
4,-4 V for independent validation. Keep the 200 degree arm software
cutoff and a physical power disconnect; the cutoff does not stop coasting.
Use the working pendulum encoder configuration of 2400 counts/rev (600 PPR x4); verify calibration and signs before use.

For each cleaned CSV:
```matlab
[u,arm_pos,arm_vel,pend_pos,pend_vel] = load_bigben_coupled_data('test_3V.csv');
```
In Parameter Estimator map V to u and the four outputs to matching
timeseries. Make a separate experiment for each recording; use actual
sample times and zero-order hold input. Store each experiment before
loading the next. Fit both joint responses; use measured angles as well
as rates if rate quantization is significant. Normalize channel residuals
if fitting multiple quantities with different numerical scales.
Do not include validation runs in estimation.

## First estimation
Start by simulating with all initial values fixed. Then estimate J0, Ke,
b0, Fc0; keep Kt fixed initially. Inspect both joint responses.
Attempt independent Kt estimation only after confirming that the fixed
pendulum properties supply enough information to constrain the fit. Do not
release all mechanical parameters at once. Later refine b1, Fc1 or J1r if
the pendulum response requires it. Fixed measured geometry and mass: m1,
L0, l1 and g; fixed measured Rm. J1t=J1r initially, J1a=0 provisional.
Keep eps0 and eps1 fixed. Use positive bounds for inertia and motor
constants and nonnegative bounds for friction. Save validation separately.

## Limitations
Initial estimates are conditional, not verified physical constants.
J1r is COM-axis inertia; do not use pivot inertia here. L0 must be
verified as shortest radial distance from arm axis to hinge origin.
The principal-axis approximation of the Allen key may miss cross
inertia and COM offset along the hinge direction.
Friction uses a narrow linear transition around zero velocity
(0.05 rad/s) rather than exact sign to avoid numerical chatter.
There is no separate dead-zone or static-friction model.
Voltage is a nominal PWM command; no measured driver voltage or current.
At V=0 the motor is assumed electrically disconnected (confirm H-bridge).
Do not use the model to design upright control until you verify the
drive/coast convention, friction linearization, and independent validation.
