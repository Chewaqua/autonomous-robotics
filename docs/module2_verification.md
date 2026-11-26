[module2_verification.md](https://github.com/user-attachments/files/35441079/module2_verification.md)
# Module 2 — PID Control and Controlled Pendulum Verification

## Overview

Module 2 adds a discrete feedback controller to the C++/MuJoCo robotics project. The controller was implemented independently of MuJoCo, checked against a simple numerical plant, and then connected to a motor-actuated pendulum. The work extends the passive pendulum from Module 1 while retaining the project's C++20, CMake, Ninja, GoogleTest/CTest, and headless-simulation workflow.

**Verification status:** The final clean verification build shown during development passed **64 of 64 CTest tests**. This includes the existing tests, PID controller unit tests, and five controlled-pendulum integration tests.

> This document records the implementation and numerical outputs demonstrated during development. It is not a new execution of the repository. Regenerate the CSV files and rerun the commands below when verifying another checkout.

## Implementation

### Independent PID controller

The reusable `PIDController` accepts a desired angle, measured angle, and time step and returns a bounded control command. Its control law is:

```math
e_k = r_k - y_k, \qquad I_k = I_{k-1} + e_k\,\Delta t
```

```math
u_k = K_p e_k + K_i I_k - K_d\frac{y_k-y_{k-1}}{\Delta t}
```

The derivative term uses the **change in measurement** instead of the change in error, avoiding a derivative kick caused solely by a setpoint change. On the first call, there is no previous measurement, so the derivative contribution starts at zero.

Implementation checks include:

- Validation that controller gains and torque limits are finite and valid, and that each input angle and `dt` is finite, with `dt > 0`.
- Checks for nonfinite intermediate calculations, including error, derivative, integral candidate, and candidate torque.
- Output saturation to the configured minimum and maximum torque.
- Conditional integral accumulation (anti-windup): accumulation is suppressed when the candidate output exceeds a limit and the current error would push it further into saturation.
- Updating persistent controller state only after a successful calculation, so invalid inputs or arithmetic overflow do not leave partially updated controller state.
- A `reset()` operation that clears accumulated error and previous-measurement history.

In the development version, controller commands were limited to **−2 to +2**. When used with the controlled pendulum's motor with `gear="1"`, these represent torque limits in N·m.

### Toy first-order numerical plant

The standalone demonstration (`src/toy_plant_demo.cpp`) uses the update equation

```math
x_{k+1} = x_k + \frac{u_k-x_k}{\tau}\,\Delta t
```

The demonstrated conditions were `x(0) = 0`, setpoint `0.5`, `tau = 0.5`, and `dt = 0.01 s`. Three control configurations were compared:

| Configuration | Kp | Ki | Kd |
|---|---:|---:|---:|
| P | 2.0 | 0.0 | 0.0 |
| PI | 2.0 | 1.0 | 0.0 |
| PID | 2.0 | 1.0 | 0.1 |

Each run begins from a fresh plant state and controller state. The demonstration writes the time history, including an initial sample at `t = 0`, with the CSV fields `time,setpoint,plant_state,error,control_output`:

- `toy_p.csv`
- `toy_pi.csv`
- `toy_pid.csv`

The 30-second comparison produced these observations:

| Configuration | Observed behavior | Reported 2% settling time |
|---|---|---|
| P | Approached about `0.333333`, leaving a steady-state error of about `0.166667`; did not reach the target tolerance | Not settled within 30 s |
| PI | Approached the `0.5` setpoint without observed overshoot | 7.76 s |
| PID | Approached the `0.5` setpoint without observed overshoot | 7.60 s |

For these runs, the reported overshoot was **0**. The 2% settling band around the nonzero `0.5` setpoint was **[0.49, 0.51]**. Settling time means the response enters the band and remains inside it for the rest of the observation window; entering the band briefly is insufficient.

The project plots compare `plant_state` and `setpoint` against simulation time. P control exhibits steady-state error, while PI and PID remove most of that error over the observation period. These observations apply to the simple first-order plant and do **not** imply the same gains or response for the physical pendulum.

### MuJoCo pendulum integration

`models/pendulum_controlled.xml` adds a named motor actuator to the Module 1 pendulum:

```xml
<actuator>
    <motor name="pendulum_motor" joint="rotation"
           gear="1" ctrllimited="true" ctrlrange="-2 2"/>
</actuator>
```

The demonstrated model retains the hinge named `rotation`, gravity `(0, 0, -9.81)`, and a MuJoCo simulation time step of `0.002 s`. The pendulum includes the original capsule rod and spherical weight. The motor acts on the hinge while the physics simulation advances with `mj_step`.

In `src/pendulum_controlled.cpp`, the program:

1. Loads the controlled model and allocates MuJoCo data using `std::unique_ptr` with the respective MuJoCo deleters.
2. Looks up `pendulum_motor` with `mj_name2id(..., mjOBJ_ACTUATOR, ...)` and rejects a missing name.
3. Initializes the hinge angle and angular velocity to zero and calls `mj_forward`.
4. Calculates controller output from the desired angle and current `data->qpos[0]`, writes it to `data->ctrl[actuatorID]`, then advances the simulation using `mj_step`.
5. Resets simulation data and uses a fresh controller for each gain configuration.
6. Logs the initial state and subsequent time history in CSV format.

The demonstrated closed-loop setpoint was **0.5 rad**. Each controlled-pendulum CSV uses the columns:

`time,setpoint,angle,angular_velocity,applied_torque,error`

The four runs are written to `pendulum_controlled_run1.csv` through `pendulum_controlled_run4.csv`.

## MuJoCo gain-sweep results

The four control settings used for the controlled pendulum were:

| Run | Kp | Ki | Kd | Torque limit |
|---|---:|---:|---:|---|
| 1 | 2.0 | 0.0 | 0.1 | [−2, 2] |
| 2 | 5.0 | 0.0 | 0.1 | [−2, 2] |
| 3 | 5.0 | 0.0 | 0.5 | [−2, 2] |
| 4 | 5.0 | 2.7 | 0.5 | [−2, 2] |

At **20 s** of simulated time, the reported outputs were:

| Run | Maximum angle (rad) | Overshoot above 0.5 rad (rad) | Final absolute tracking error (rad) | 2% settling |
|---|---:|---:|---:|---|
| 1 | 0.317036 | 0 | 0.343445 | Not settled in 20 s |
| 2 | 0.529276 | 0.0292758 | 0.222817 | Not settled in 20 s |
| 3 | 0.456870 | 0 | 0.221300 | Not settled in 20 s |
| 4 | 0.499591 | 0 | 0.000409242 | 10.382 s |

**Interpretation:** Increasing proportional gain from run 1 to run 2 produced faster initial motion and an overshoot, but did not eliminate sustained tracking error. Increasing derivative gain in run 3 changed the transient and suppressed overshoot in this comparison, but did not by itself remove the long-term error. Adding integral action in run 4 achieved the best final tracking of the four demonstrated configurations, with the response settling within the ±0.01 rad band after approximately 10.382 s.

The run 4 angle plot shows an oscillatory transient that decays toward the `0.5 rad` reference; a zoomed view of the latter part of the run was also produced. The reported results are specific to this model, initial condition, controller timing, actuator limit, and gain choices.

### Metrics definitions

- **Maximum angle:** Largest observed hinge angle over the simulation, including the initial condition.
- **Overshoot (absolute):** `max(0, maximum_angle - target_angle)` for this positive step setpoint.
- **Final absolute tracking error:** `abs(target_angle - final_angle)`.
- **Settling time:** First time after which all subsequent angle samples remain inside the tolerance band. Here the band is `target ± 0.02 * abs(target)`, i.e. **0.49–0.51 rad** for a `0.5 rad` target. If the response leaves the band again, settling is delayed until the final re-entry. If it has not remained inside by the simulation's end, report **not settled within the run**, not an invented settling time.

For a sample-based implementation, record each time the absolute error is *outside* tolerance, then determine settling from the subsequent sample, provided the run ends inside tolerance. Avoid multiplying a timestamp that is already in seconds by the time step again.

## Automated verification

### PID controller tests

The standalone PID test suite covers controller calculations, gain and input validation, output limits, reset behavior, and state-preserving exceptions. Demonstrated edge-case tests include:

- NaN and infinity in gains, torque limits, input angles, and time steps.
- Zero or negative `dt`.
- Error and derivative arithmetic overflow.
- Preservation of controller state when an invalid input or overflow causes a calculation to throw.

### Controlled-pendulum integration tests

Five GoogleTest cases were added under `ControlledPendulumTest`:

| Test | Purpose |
|---|---|
| `ActuatorExists` | Loads the controlled MJCF; verifies one actuator and that `pendulum_motor` can be found by name |
| `TorqueStayWithinLimits` | Steps the controlled simulation and checks command values remain finite and inside [−2, 2] |
| `StatesRemainFinite` | Steps the simulation and checks angle and angular velocity remain finite after each physics update |
| `SetPointTracking` | Runs the selected PID gains for 10,000 steps (`20 s`) and checks final angle is within 2% of `0.5 rad` |
| `RepeatableAfterReset` | Repeats the same run after resetting both MuJoCo data and controller state, comparing recorded angle and angular-velocity trajectories within `1e−9` |

The repeatability test also verifies both trajectories have matching sample counts. The final observed CTest result was **64/64 passed**, including these five integration tests.

### Build and execution

From the repository root, a clean verification build can be performed with:

```bash
cmake -S . -B build-verification-m2 -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build-verification-m2
ctest --test-dir build-verification-m2 --output-on-failure
```

To regenerate the demonstration results from the project root, use the corresponding executables in the chosen build directory, for example:

```bash
./build-verification-m2/toy_plant_demo
./build-verification-m2/pendulum_controlled
```

These programs use relative model/output paths, so execute them from the repository root unless you have adjusted the paths. Confirm the actual CMake target names if they have been changed.

## Repository files and collaboration handoff

Module 2 work shown during development includes:

- `src/pid_controller.h`, `src/pid_controller.cpp` — reusable controller.
- `src/toy_plant_demo.cpp` — first-order toy-plant comparisons and CSV generation.
- `models/pendulum_controlled.xml` — pendulum motor actuator.
- `src/pendulum_controlled.cpp` — controlled MuJoCo simulations and CSV generation.
- `tests/pid_controller_test.cpp` and `tests/pendulum_controlled_test.cpp` — controller and integration tests.
- Changes to `CMakeLists.txt` to compile and link new executables and test targets.
- `docs/module2_verification.md` — this verification and handoff document.

Other controller examples and tests were also present in the development workspace (including P and PI variants); consult `git ls-files` for the exact committed file inventory.

The Module 2 implementation was pushed to the feature branch **`m2-s`** with commit **`494d8bf`** (`Implement Module 2 PID Control and Pendulum Integration`). The clean-build directory `build-verification-m2/` was excluded from the committed source. This verification document can be committed separately without changing the tested implementation.

### Final review notes

- The toy plant and MuJoCo pendulum are different dynamic systems. Do not compare their settling times as though they were the same experiment.
- All reported settling times describe a finite measured interval, not a proof of stability for arbitrary initial conditions, parameters, disturbances, or simulation durations.
- The selected gains were demonstrated to track this **downward-equilibrium pendulum's** `0.5 rad` setpoint under the tested conditions; other setpoints or an inverted pendulum would require separate analysis and tuning.
- The motor is torque-limited. Reusing the PID class does not make all gain choices stable or accurate.
- Keep generated build outputs out of version control. If CSV results and plots are committed later, label their exact gain settings, duration, units, and source run.
- Before merging with a teammate's Module 2 branch, compare the common Module 1 baseline, interfaces, simulation assumptions, test coverage, and recorded results, and rerun a clean build and full CTest suite.

## Completion summary

Module 2 demonstrates independent discrete PID control, conditional anti-windup and input safety checks, a first-order numerical plant comparison, a motor-controlled MuJoCo pendulum, measured overshoot and settling results, CSV/plot evidence, and passing automated verification. The next integration step is peer review and merging the agreed implementation, not adding unrelated new architecture.
