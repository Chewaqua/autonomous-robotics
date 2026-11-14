[README.md](https://github.com/user-attachments/files/34863505/README.md)
# Autonomous Robotics Simulation & Control Framework

A collaborative **C++20 + MuJoCo** project for learning robotics simulation, feedback control, and software verification. The project is built incrementally: first establish reliable C++ tooling, then study the physics of a pendulum, and next introduce feedback control before moving to more complex robots.

**Current implemented baseline: Module 1 — MuJoCo pendulum modeling and free-response simulation.** Module 2 (discrete PID and controlled motion) is **planned, not implemented** in this baseline.

## Implemented features

### Module 0 — C++ project infrastructure

- CMake/Ninja build targeting C++20.
- `robot_core` static library and `Robot_Example` executable, demonstrating separate compilation and linking.
- GoogleTest/CTest integration with a controller-output test.
- Git-based collaboration and reproducible out-of-source builds.

The Module 0 `moveRobot()` function is a console-output example, **not** a motor controller or an autonomous robot.

### Module 1 — MuJoCo modeling and dynamics

- Headless MuJoCo integration using the C API.
- Model and simulation-state ownership through `std::unique_ptr` with MuJoCo's native deleters.
- Custom MJCF pendulum (`models/pendulum.xml`): a capsule rod and sphere within one rotating rigid body, connected by a hinge.
- A five-second free-response simulation (`pendulum_sim`) that records time, joint angle, and angular velocity to CSV.
- Simulation reset and replay from identical initial conditions, producing two logged runs.
- `model_inspector` executable that reports compiled model counts, mass, center of mass, principal inertia, hinge properties, damping, gravity, and timestep.
- Negative loading checks for a missing MJCF file and an intentionally invalid MJCF file.
- Experiments investigating changes in gravity, damping, proportional mass scaling, and mass distribution, documented in `docs/model_physics_experiments.md`.

**Current simulation is passive:** there is no hinge motor, PID controller, obstacle avoidance, or navigation system yet.

## Development environment

The project was developed on **CachyOS Linux** with Code - OSS. Its verified Module 1 environment used:

| Component | Version / choice |
| --- | --- |
| Language | C++20 |
| Build system | CMake + Ninja |
| Compiler during verification | GNU C++ 16.2.1 |
| Physics engine | MuJoCo 3.16.0 |
| Testing | GoogleTest 1.18.0 + CTest |

Other compatible compiler or MuJoCo setups may work, but the above is the environment documented during Module 1 verification.

### Install the build tools (CachyOS / Arch-based Linux)

```bash
sudo pacman -Syu
sudo pacman -S --needed base-devel gcc clang cmake ninja git gdb gtest
```

`clang`, `gdb`, and an editor are useful for development but are not required to execute the already-built programs. The MuJoCo runtime and development headers must be installed separately.

### Configure MuJoCo

The current CMake project expects MuJoCo to be installed at:

```text
$HOME/dev/mujoco-3.16.0
```

That installation should contain the `include/mujoco/` headers and the MuJoCo shared library in `lib/`.

If your local installation is elsewhere, configure CMake with an explicit `MUJOCO_ROOT`:

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug \
  -DMUJOCO_ROOT="$HOME/path/to/your/mujoco-installation"
```

**Note:** CMake currently looks for the MuJoCo native library using `find_library()` and the local MuJoCo installation. Depending on your system's runtime linker configuration, you may also need to make that library discoverable when launching executables (for example, through your system's library search paths). The project does not bundle MuJoCo.

## Clone, build, and test

Clone the private repository after obtaining access and configuring GitHub authentication:

```bash
git clone git@github.com:Chewaqua/autonomous-robotics.git
cd autonomous-robotics
```

From the **repository root**, configure and build:

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build
```

Run all registered GoogleTest cases through CTest:

```bash
ctest --test-dir build --output-on-failure
```

At the end of Module 1, the verification run reported **6/6 tests passing**. This result was recorded during the Module 1 verification; it is not a claim that every future commit has been tested.

### Executables

Run these commands **from the repository root** because the MuJoCo programs read `models/pendulum.xml` using a relative path:

```bash
./build/Robot_Example
./build/pendulum_sim
./build/model_inspector
```

- **`Robot_Example`** — runs the original Module 0 console demonstration.
- **`pendulum_sim`** — loads the pendulum, initializes the hinge angle and angular velocity, simulates five seconds, resets, and repeats the run.
- **`model_inspector`** — prints properties of the compiled MJCF model.

The simulation writes `pendulum_run1.csv` and `pendulum_run2.csv` in the current working directory. Both contain:

```csv
time,angle,angular_velocity
```

Each file includes the initial sample at time zero and the subsequent physics steps. Generated `*.csv` files are ignored by Git. The experiment data can be plotted in a spreadsheet tool such as LibreOffice Calc.

## Pendulum baseline

The committed `models/pendulum.xml` defines:

| Property | Baseline value |
| --- | --- |
| Joint | Single hinge named `rotation` |
| Hinge axis | `(0, 1, 0)` |
| Capsule rod mass | 0.1 kg |
| Sphere mass | 0.4 kg |
| Total rotating mass | 0.5 kg |
| Sphere location in body frame | `(0, 0, -0.9)` m |
| Gravity | `(0, 0, -9.81)` m/s² |
| Joint damping | 0 |
| Physics timestep | 0.002 s |
| Initial joint angle | 0.5 rad |
| Initial joint velocity | 0 rad/s |
| Steps per five-second run | 2,500 |

The `model_inspector` output for this model reported a center of mass at `(0, 0, -0.82)` m in the body frame and principal inertias of approximately `(0.0228646, 0.0228646, 0.00106865)` kg·m².

In the final documented verification, the two five-second runs reported matching displayed final angles (`-0.360356` rad) and velocities (`1.13782` rad/s). See the automated repeatability test for comparison of full trajectories rather than only their printed endpoints.

## Automated test coverage

CTest discovers six test cases in the Module 1 baseline:

| Test | Purpose |
| --- | --- |
| `CapturedOutputTest.RobotOutput` | Checks the Module 0 console example |
| `PendulumTimeTest.FinalNearExpected` | Runs 1,000 steps and checks the resulting simulated time (2 s at the baseline timestep) |
| `RepeatableTest.IsRepeatable` | Compares state trajectories after a reset and replay |
| `NumericalStatesTest.isValidState` | Checks simulation time, angle, and angular velocity remain finite |
| `ModelLoadingTest.MissingModel` | Verifies that MuJoCo rejects a nonexistent MJCF file and reports an error |
| `ModelLoadingTest.InvalidMJCF` | Verifies that MuJoCo rejects intentionally invalid MJCF and reports an error |

The **1,000-step test and five-second simulation are distinct checks**. Their durations differ because `steps × timestep = simulated time`.

For an independent clean-build verification, use a fresh build directory:

```bash
cmake -S . -B build-verification -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build-verification
ctest --test-dir build-verification --output-on-failure
```

The build directories are excluded through `.gitignore`.

## Repository layout

```text
autonomous-robotics/
├── CMakeLists.txt
├── README.md
├── .gitignore
├── models/
│   ├── pendulum.xml                  # Valid baseline pendulum
│   └── model_test.xml                # Intentionally invalid MJCF test fixture
├── src/
│   ├── main.cpp                      # Module 0 example
│   ├── controller.h
│   ├── controller.cpp                 # Module 0 example implementation
│   ├── pendulum.cpp                   # Headless simulation and CSV logging
│   └── model_inspector.cpp           # Compiled model inspection
├── tests/
│   ├── controller_test.cpp
│   ├── pendulum_test.cpp
│   ├── simulation_repeatability_test.cpp
│   ├── valid_numerical_states_test.cpp
│   └── model_loading_test.cpp
└── docs/
    ├── model_physics_experiments.md
    └── module1_verification.md
```

## Documentation

- [Module 1 physics experiments](docs/model_physics_experiments.md) — hypotheses, parameters, observations, conclusions, and free-response explanation.
- [Module 1 verification](docs/module1_verification.md) — environment, fresh-build commands, CTest results, simulation outputs, and observed limitations.

## Collaboration and next milestone

The team selected the `m1-s` implementation as its **shared Module 1 baseline**, which has now been merged into `main`. Future development should branch from the agreed `main` commit rather than from the previous alternative Module 1 implementation.

The next milestone is **Module 2: feedback control and discrete PID**. The planned sequence is to learn and unit-test P/PD/PID control using a small numerical example, then add a hinge actuator to the existing MuJoCo pendulum and evaluate setpoint tracking, torque limits, overshoot, and settling behavior. These capabilities are **not implemented yet**.

The shared learning workflow is: brief concept and independent example → developer-written implementation → code review/debugging → automated test and recorded evidence. Additional architectural complexity should be agreed upon before being introduced.

## Limitations

- Only a single passive hinge pendulum is currently modeled; there is no multi-joint robot, autonomous navigation, or PID control yet.
- MuJoCo is a local external dependency, and the current build is validated primarily on the team's CachyOS setup; no cross-platform CI result is claimed.
- Model paths in the current executables are relative to the working directory; run them from the repository root.
- The recorded six-test result verifies a defined set of Module 1 behaviors, not every possible physical or runtime failure.
- The project is an educational simulation framework, not a real-time or safety-certified robotics system.
