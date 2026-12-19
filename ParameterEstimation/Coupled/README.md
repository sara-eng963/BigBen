# BigBen coupled parameter estimation preparation

This folder contains the four-state nonlinear Furuta model for **manual** use with the official Simulink Parameter Estimator app. The values in `bigben_coupled_parameters.m` are initial guesses, not fitted results. SI units are used throughout.

## Open and import

In MATLAB, change directory to this folder and run:

```matlab
open_parameter_estimator
```

This opens the official Parameter Estimator app with the five estimation experiments and first four free parameters already selected. Review the displayed experiment signals and parameters, then press **Estimate** yourself. No optimization is run by the preparation script. The setup is stored in `BigBen_Coupled_ID_setup.mat` as an `sdo.SessionInterface` object. To regenerate it from the CSV files, run `si = prepare_parameter_estimator; save('BigBen_Coupled_ID_setup.mat','si')`.

If the `.slx` file is absent, run `build_bigben_coupled` once first. The builder refuses to overwrite an existing model. It stores each scalar parameter in the model workspace, with a separate Constant block referencing it.

`prepare_experiments` imports the seven CSVs with their original timestamps. It creates five `timeseries` variables per trial: `est_3V_*`, `est_neg3V_*`, `est_5V_*`, `est_neg5V_*`, `est_8V_*`, `val_4V_*`, and `val_neg4V_*`. The suffixes are `input`, `arm_position`, `arm_velocity`, `pendulum_position`, and `pendulum_velocity`. The voltage series uses zero-order hold. `bigben_trials` also holds the same data in a structure. The `raw` recordings are reference only. The `test_8V.csv` file is an unchanged copy of the user-supplied `test_coupled_8V_repeat.csv`, replacing the earlier 8 V recording; its pendulum sign convention is assumed to match the corrected coupled data.

## Parameter Estimator setup

The saved setup contains one experiment for each of the five `est_*` trials. Each experiment uses its `*_input` series as the measured input to root Inport `V` and its four corresponding outputs. Keep the two `val_*` trials for validation after estimation. Do not rename or replace the measured data variables.

Select these **model workspace** scalar parameters for the first estimation:

| Parameter | Initial | Minimum | Maximum | Scale |
| --- | ---: | ---: | ---: | ---: |
| `J0` | 0.0049842 | 1e-6 | Inf | 0.005 |
| `Ke` | 0.39589 | 1e-6 | Inf | 0.4 |
| `b0` | 0.0082652 | 0 | Inf | 0.008 |
| `Fc0` | 0.14763 | 0 | Inf | 0.15 |

Keep `Kt = 0.45837` and all other parameters fixed initially. If the data constrain it, you may later release `Kt` independently; identifiability is not guaranteed. If necessary, later consider `J1r = 4.0562e-5`, `b1 = 1.3008e-5`, and `Fc1 = 1.7515e-4`. Keep all estimated variables continuous. Review the response plots and press **Estimate** yourself.

## Equations and assumptions

The mass matrix, Coriolis terms, and gravity term match `Modeling/Analytical (lagrangian)/run_full_nonlinear_model.m` at commit `56f398d`. Here `lc` is named `l1`. The changes are viscous plus piecewise-linear Coulomb friction at both joints, and the output-referred motor relation `Kt*(V-Ke*w0)/Rm` while voltage is nonzero. At exactly zero commanded voltage, motor torque is set to zero to represent an electrically disconnected driver during coasting. That driver behavior still needs hardware verification. Motor inductance is neglected. No gearbox ratio or voltage dead-zone compensation is applied. `Vdead = 1.9 V` is measured but unused so friction is not counted twice. Voltage is commanded equivalent PWM voltage, not measured terminal voltage.

The arm-only `J0` estimate excludes the pendulum; arm mass inertia is not added again. `J1r = J1_pivot - m1*l1^2`, `J1t = J1r`, and `J1a = 0` are starting approximations. The Allen key makes exact pendulum symmetry unlikely. `Kt` is an assumed output-referred constant; it is not a measurement and is not forced equal to `Ke`.

Internally, `theta1 = 0` is upright and `theta1 = pi` is downward. Initial states are `[theta0,w0,theta1,w1] = [0,0,pi,0]`. The root `pendulum_position` output is `theta1-pi`, matching zero at the hanging position in the CSV. The corrected CSV angle and velocity signs are used as supplied. All positions are radians, all velocities radians per second. The model is continuous with `ode45`, maximum step `0.005 s`, and stop time `3.5 s`.

The `-5 V` run hit the arm travel cutoff during coasting but includes its complete powered interval. Check its fit with that limitation in mind. The model assumes ideal rotational symmetry around the arm axis and omits effects not represented in the source equations.

The repository's `BigBen_coupled_acquisition.cpp` logger uses 1480 arm counts/revolution and the working pendulum calibration of 600 PPR × 4 = 2400 counts/revolution. Verify the encoder direction against the mathematical coordinates before using new recordings. The logger's `MAX_V = 5.0` is its initial test limit; the supplied 8 V repeat recording is kept as provided and is not claimed to have been produced by that exact firmware configuration.

## Accepted first-pass result

The user accepted the Parameter Estimator result displayed as `J0 = 0.0048619`, `Ke = 0.45482`, `b0 = 0.0054555`, and `Fc0 = 0.14609`. These displayed values are stored in `bigben_coupled_accepted_parameters.m`; other parameters retain their initial values. The screenshot does not expose more digits. The `.slx` model workspace and the prepared estimation session still contain the initial guesses, allowing the estimation to be reproduced. To use the accepted values in a later simulation, apply the returned structure to a separate model copy or update the four model workspace variables deliberately.
