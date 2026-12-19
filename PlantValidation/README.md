# Compare the Simscape plant with coupled identification recordings

In MATLAB R2025a, set Current Folder to `BigBen-Main-R2025a` and run:

```matlab
open_bigben_plant_estimator
```

This opens `BigBen_Simscape_Pulse_ID` and the Simulink Parameter Estimator
with seven measured pulse experiments. The five recordings in
`ParameterEstimation/Coupled/data/estimation` are the original estimation
set; `test_4V` and `test_neg4V` come from the separate validation folder.
The session contains measured experiments only and does not start an
estimation or a simulation. Use the app to simulate and plot the model
responses against the measured signals.

The validation model is a copy of the working `main` controller test with
the controller disconnected from the motor-voltage input. Its root input
`V` drives the same electromechanical and Simscape plant used by the hybrid
model. The four outputs have the same names and units as the coupled ID
model: `arm_position` (rad), `arm_velocity` (rad/s),
`pendulum_position` (rad from hanging), and `pendulum_velocity` (rad/s).
The imported Simscape joint reports about pi radians at hanging, so the
output subtracts pi. `open_bigben_plant_estimator` sets the initial target
to 180 degrees and loads the accepted `fit` from `main`.

Compare the powered pulse interval first. The CSV `input` is commanded
PWM-equivalent voltage, not a measured motor-terminal voltage. The shared
Simscape motor in this R2025a copy now gives zero torque when commanded
voltage is zero, matching the coupled ID model's coast assumption. Its
nonzero-voltage torque still uses `Kt/Rm*(V-Ke*w0)`.
The negative 5 V recording reached the arm travel
limit during coast. The 8 V pendulum sign convention was assumed in the
original data preparation.

`BigBen_Coupled_ID.slxc` is a compiled cache. The source mathematical model
is `ParameterEstimation/Coupled/BigBen_Coupled_ID.slx`; it is not needed to
run this Simscape comparison.

## Optional parameter estimation on the Simscape plant

The `BigBen_Simscape_Pulse_Coast_ID` test copy was made before the shared
motor was corrected. Its extra zero-torque switch is now redundant; both
validation models use the same coast behavior. The clean `origin/main`
source is unchanged.

Run `open_bigben_plant_coast_estimator` to compare all seven recordings
against this coast variant. Run `open_bigben_plant_coast_estimation` to
open a separate estimator session with `fit.J0`, `fit.Ke`, `fit.b0`, and
`fit.Fc0` free. That session includes only the five original estimation
recordings. Use the +/-4 V trials afterward as held-out validation. The
scripts prepare the app but do not press Estimate or run simulations.

The -5 V trial reached an arm travel limit during coast, and the voltage
series is commanded PWM-equivalent voltage. Review those limitations
before accepting a new fit. Never write estimated values into
`furuta_parameters.m` until the held-out response has been checked.
