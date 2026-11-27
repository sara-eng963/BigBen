# BigBen — Furuta pendulum

BigBen uses the team's SolidWorks URDF in Simscape Multibody. One Simulink model runs PID, pole placement, LQR, and a zero-voltage baseline on the same plant. This checkout contains the complete R2025b model set. The exports passed a smoke test in R2026a. Execution in R2025b is pending.

## Run the actual model

Use MATLAB with Simulink, Simscape, Simscape Multibody, and Control System Toolbox. Simulink Control Design is needed to regenerate the linearization.

In MATLAB, start in the repository root.

```matlab
start_bigben
open_system('BigBen_Controller_Test')
```

Run `start_bigben` once per clean MATLAB session, or after updating the plant's linearization or the controller scripts. It adds project folders to the search path, loads the actual voltage-input `linsys2.mat`, checks and orders its states through `analyze_simscape_linearization.m`, and prepares the motor parameters, pole-placement gains, LQR gains, and PID gains.

| Selector | Mode |
| --- | --- |
| 1 | PID, with integral action on arm-position error |
| 2 | Pole placement |
| 3 | LQR |
| 4 | Zero applied motor voltage |

## Test the controllers

Open `BigBen_Plant` from the top model. In `Joint_Pendulum` under **Rz → State Targets**, enable the position target in radians and set it to `bigBenUpright + deg2rad(5)` for a +5° release. Set the arm position and both joint rate targets to zero. The raw upright position is approximately +0.0487° in the imported frame.

Use the same release angle, rates, solver, duration, and actuator limits for every controller. Try +5° and −5° first. Log the arm and pendulum angles, both rates, and commanded voltage. The current controllers stabilize around upright. 

Use mode 4 for open-loop checks. Zero voltage still permits back-EMF braking as the arm moves. The saved plant uses zero explicit joint damping. Record any test-only damping and motor assumptions when reporting these results.

## What the current model uses

| Source | Purpose |
| --- | --- |
| `Modeling/BigBen_Controller_Test.slx` | Original stabilization model with four selector modes |
| `Modeling/Subsystems/BigBen_Plant.slx` | CAD-derived mechanics with torque input and position, velocity and acceleration outputs |
| `Modeling/Subsystems/Electromechanical.slx` | Converts commanded voltage to torque and uses arm velocity for back-EMF |
| `Modeling/Subsystems/Pid_Controller.slx` | Angle and rate feedback with arm-error integration |
| `Modeling/Subsystems/Lqr.slx`, `Pole_Placement.slx` | Team controller references |
| `Control/design_simscape_*.m` | Design and check gains from the actual linearization |
| `Modeling/Linearization/linsys2.mat` | Actual voltage-input linearization and upright operating-point evidence |
| `URDF/BigBen/urdf/BigBen.urdf` and `URDF/BigBen/meshes/` | Mechanical export and meshes resolved at runtime |
| `Modeling/BigBen_Hybrid.slx` | Hybrid swing-up and Stateflow stabilization model |
| `Control/design_simscape_swingup.m` | Energy parameters, optimized gains and switching thresholds |
| `Control/swingup_controller.m` | Standalone energy-based swing-up implementation |
| `Control/Optimization/optimize_swingup.m` | Swing-up gain optimization for LQR |
| `Control/Optimization/optimize_swingup_all_controllers.m` | Joint optimization across PID, Pole Placement and LQR |

The state order is `[theta0; dtheta0; theta1; dtheta1]` in rad and rad/s, with controller output in V. The PID subtracts the raw upright offset before using the pendulum angle. For comparisons, check that all three controllers use the same upright origin. The exported smoke test reproduced an arm offset of about -4.86 degrees with the current LQR branch.

When dynamics change, verify the upright operating point and regenerate the linearization with the controller opened at the motor-voltage input. Keep the arm-rate back-EMF connection inside the plant and export the four named state outputs. Run the shared analysis on the new result before retuning the controllers. Preserve `linsys1.mat` as the reference-plant baseline.
## Hybrid Swing-Up and Stabilization

The hybrid controller extends the original stabilization model with
energy-based swing-up and automatic switching between swing-up
and upright stabilization using Stateflow.

### Running the hybrid model
For swing-up testing, configure the plant initial conditions:

- Pendulum position: 175 degrees (in radians).
- Arm position: 0 rad.
- Initial joint velocities: 0 rad/s.
- Simulation duration: 20 seconds.

From the repository root, run:

```matlab
start_bigben
design_simscape_swingup
open_system('BigBen_Hybrid')
```

The hybrid model additionally requires Stateflow.

The main controller selector supports:

| Selector | Mode |
| --- | --- |
| 1 | PID |
| 2 | Pole Placement |
| 3 | LQR |
| 4 | Zero applied voltage |
| 5 | Standalone energy-based swing-up |
| 6 | Hybrid swing-up and stabilization |

For automatic swing-up and stabilization, select mode 6.

The stabilization controller is selected using the workspace
parameter `SU_stabController`:

| Value | Stabilization controller |
| --- | --- |
| 1 | PID |
| 2 | Pole Placement |
| 3 | LQR |

All three stabilization controllers use the same optimized
hybrid swing-up parameters.

### Energy-Based Swing-Up

The pendulum energy is calculated using:

$$
E = \frac{1}{2}J_p\dot{\theta}_1^2
+ mgl(1+\cos\alpha)
$$

The target energy and energy error are:

$$
E_d = 2mgl
$$

$$
e_E = E_d-E
$$

The hybrid swing-up voltage command combines energy feedback
with rotary arm position and velocity feedback:

$$
V_m = K_{SU}e_E\dot{\theta}_1\cos\alpha
-K_{p,a}\theta_0-K_{d,a}\dot{\theta}_0
$$

The commanded voltage is saturated to ±12 V.

### Pendulum Angle Correction

The pendulum angle is corrected relative to the actual upright
position and wrapped between -180 and +180 degrees:

$$
\alpha = \operatorname{atan2}
(\sin(\theta_1-\theta_{upright}),
\cos(\theta_1-\theta_{upright}))
$$

This allows the controllers to recognize physically equivalent
upright positions after complete pendulum rotations.

The raw pendulum angle is preserved for motion analysis and logging.

### Stateflow Implementation

The `Hybrid_Controller` chart runs at a sample time of 1 ms
and contains two states:

```mermaid
stateDiagram-v2
    [*] --> SWING_UP
    SWING_UP --> STABILIZATION: Capture conditions satisfied
    STABILIZATION --> SWING_UP: Pendulum exceeds exit angle
```

- `SWING_UP`: Executes the energy-based control law.
- `STABILIZATION`: Applies the selected stabilization controller.
- Both states enforce the ±12 V voltage limit.

Transition to stabilization requires:

- Absolute corrected pendulum angle <= 15 degrees.
- Absolute pendulum angular velocity <= 7 rad/s.

The controller returns to swing-up when the absolute corrected
pendulum angle reaches 25 degrees.

The 10-degree difference provides switching hysteresis.

### Parameter Optimization

A numerical grid search was performed using the nonlinear
Simscape model and logged simulation signals.

| Parameter | Search values |
| --- | --- |
| Energy gain | -250, -400, -500, -750, -1000 |
| Arm proportional gain | 0, 0.1, 0.25, 0.5 |
| Arm damping gain | 0, 0.025, 0.05, 0.1 |
| Stabilization controller | PID, Pole Placement, LQR |

A total of 240 simulations were performed across 80 gain
combinations and three stabilization controllers.

Successful configurations were required to:

- Complete the 20-second simulation.
- Enter and remain in stabilization without switching back.
- Maintain pendulum error within 5 degrees and angular
  velocity within 1 rad/s for at least the final 2 seconds.
- Respect the ±12 V voltage limit.

Common configurations were ranked according to worst-case
pendulum travel, arm excursion, arm travel and settling time.

### Final Common Parameters

Six gain combinations successfully stabilized the pendulum
with all three controllers.

The best common tested configuration was:

| Parameter | Value |
| --- | --- |
| Energy gain | -250 |
| Arm proportional gain | 0.25 |
| Arm damping gain | 0 |
| Capture angle | 15 deg |
| Capture speed | 7 rad/s |
| Exit angle | 25 deg |
| Swing-up voltage limit | 12 V |
| Stabilization voltage limit | 12 V |

These parameters are initialized in `design_simscape_swingup.m`.

### Simulation Results

Results using the same swing-up parameters and a nominal
pendulum release angle of 175 degrees:

| Metric | PID | Pole Placement | LQR |
| --- | ---: | ---: | ---: |
| Settling time (s) | 1.602 | 1.604 | 1.667 |
| Arm excursion (deg) | 226.77 | 226.77 | 226.77 |
| Arm travel (deg) | 664.7 | 641.2 | 681.5 |
| Pendulum travel (deg) | 1069.1 | 1060.6 | 1062.4 |
| Switchbacks | 0 | 0 | 0 |
| Result | PASS | PASS | PASS |

Across the complete parameter sweep:

| Controller | Successful configurations |
| --- | ---: |
| PID | 15/80 |
| Pole Placement | 6/80 |
| LQR | 55/80 |

LQR demonstrated the greatest tolerance to different swing-up
trajectories within the tested parameter grid.

### Reproducing the Optimization

The optimization scripts are optional development tools
and are not required for normal simulation.

From the repository root:

```matlab
start_bigben
design_simscape_swingup
addpath(fullfile(pwd,'Control','Optimization'))
optimize_swingup_all_controllers
```

The optimization results are available in the MATLAB
workspace for further analysis.

### Current Limitations

The hybrid controller has been validated in nominal simulation
with all three stabilization controllers.

Further work includes:

- Reducing unnecessary arm and pendulum movement.
- Testing robustness across different initial conditions.
- Implementing additional mechanical safety limits
  and recovery logic.
- Validating motor parameters and voltage limits on hardware.
- Real-time hardware implementation and testing.
## Reference work and Git

The analytical derivation, former LQR demo and reference URDF remain in Git history at 56f398d. This checkout runs the actual CAD export.

Version the executable models and scripts, required meshes and links, and the verified linearization together. Keep caches, autosaves, SolidWorks lock files, and local run evidence outside the tracked source. Use a complete and tested R2025b export for that release, with a consistent set of referenced subsystems.
