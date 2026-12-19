# BigBen parameter identification — Yousef

> **Which data is current (2026-12-19).** The motor was replaced. `NewMotor/` holds the experiments of the NEW motor
> (six estimation runs at +-3, +-5, +-10 V and two validation runs at +-7 V, 200 Hz, see `NewMotor/README.txt`); the parameters
> estimated from them are the ones in `Modeling/Analytical (lagrangian)/furuta_parameters.m`. Everything under `Coupled/data/`
> and `bigben_coupled_accepted_parameters.m` belongs to the OLD motor and is kept only as the record of the method.

Based on main commit 90c2b6f17ec475380a31f5188f6158ff2317ddfa. Original controllers and models are preserved.

## First stage
From the repository root in MATLAB R2025b or compatible:
```matlab
addpath('ParameterEstimation')
setup_identification_plant
open_system('BigBen_ID_Plant')
```
This creates a separate SLX locally, with masses, inertia tensors, COM transforms,
pendulum pivot and viscous damping referencing the parameter struct. The original
model is not changed. Run Update Diagram (Ctrl+D) and compare nominal open-loop
motion against the original model before use. MATLAB execution is not yet verified.
If an import block parameter name differs, the setup fails and deletes its output
rather than leaving a partially modified model.

## Remaining wiring and checks
- Make a separate voltage-input identification harness referencing BigBen_ID_Plant.
- Use the actual arm rate as motor feedback and feed net arm torque to the existing
  plant torque input. For Coulomb friction on the passive pendulum, enable its
  torque input (computed motion) and connect negative Fc1*tanh(w1/eps1)
  through a Simulink-PS converter in N*m. bigben_id_torque implements both laws.
- Keep internal damping at params.b0 and params.b1; never subtract it twice.
- Verify torque and angle signs, radians, initial conditions and input/output ports.
- Use N=1 and eta=1 only for nominal comparison, not as confirmed motor specs.
  If constants are measured at the gearbox output, do not apply gear ratio twice.
  Account for reflected rotor inertia only if missing from the CAD assembly.
- Keep motor inductance omitted until its time constant warrants a fifth state.
- Friction smoothing changes the local derivative at zero velocity; document the
  chosen smoothing and use a justified local linearization for controller design.

## Experimental data
Log synchronized seconds, actual applied signed voltage, arm angle in rad,
and pendulum angle in rad (upright zero; hanging near pi). Unwrap encoder angles
and document offsets/directions and sample rate. Collect independent training
and validation trials: locked-arm pendulum decay; arm-only bounded excitation;
assembled downward equilibrium excitation. Use physical E-stop, current and
travel limits; never run an unrestricted voltage sweep. Zero driven voltage is
not equivalent to disabled/coast mode. Measure masses, COM, dimensions, motor
resistance, gear ratio and motor calibration independently. Angle/voltage data
alone cannot generally separate every motor and friction parameter.

## After identification
Update parameter values, verify physical inertia tensors and compare independent
measured/simulated responses. Recompute the upright operating point and voltage
input linearization in order [theta0,dtheta0,theta1,dtheta1]; then retune all three
controllers. Do not overwrite the saved baseline before validation.

Status: stage 1 source committed; generated SLX, Coulomb wiring, validation
harness, estimator execution and hardware measurements remain pending.
