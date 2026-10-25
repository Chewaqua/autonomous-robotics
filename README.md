# Autonomous Robotics Simulation & Control Framework

A collaborative C++20 robotics project using **MuJoCo** for physics simulation. The project is being developed incrementally, starting with a reusable C++ foundation and progressing toward robot modeling, feedback control, trajectory tracking, testing, and eventually mobile-robot navigation.

> **Current status — Module 0:** C++ development infrastructure, a basic controller example, a static library, and one GoogleTest test are implemented. MuJoCo integration and robot navigation are planned, **not yet implemented** in this repository.

## Development environment

Both contributors develop on **CachyOS** (Arch-based Linux). The build uses CMake and Ninja with a C++20 compiler.

### Install prerequisites

```bash
sudo pacman -Syu
sudo pacman -S --needed base-devel gcc clang cmake ninja git gdb gtest
```

Required for the current project: a C++20 compiler (G++), CMake, Ninja, and GoogleTest. Git is needed for collaboration. Clang and GDB are recommended developer tools.

Check your installed tools:

```bash
g++ --version
cmake --version
ninja --version
pacman -Q gtest
```

### Editor (optional)

The project can be built entirely from a terminal. On CachyOS, **Code - OSS** can be installed with:

```bash
sudo pacman -S --needed code
```

Recommended extensions: **clangd**, **CMake Tools**, **CodeLLDB**, and **Clang-Format**. The editor is optional; it is not a build dependency.

## Clone and build

After receiving access to the private GitHub repository, clone it using your configured SSH key:

```bash
git clone git@github.com:(Your Github Username Here)/autonomous-robotics.git
cd autonomous-robotics
```

Configure and compile a fresh Debug build:

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build
```

Run the example application:

```bash
./build/Robot_Example
```

The example calls `moveRobot()` from the `robot_core` static library and prints console messages. It is not yet a physics simulation.

## Run automated tests

```bash
ctest --test-dir build --output-on-failure
```

Alternatively, run GoogleTest directly:

```bash
./build/robot_tests
```

The current test (`CapturedOutputTest.RobotOutput`) checks the console output of `moveRobot()`. Passing it verifies this behavior, not the correctness of future robotics algorithms.

## Repository structure

```text
autonomous-robotics/
├── src/
│   ├── main.cpp             # Example application entry point
│   ├── controller.cpp       # Basic moveRobot() implementation
│   └── controller.h         # Controller declaration
├── tests/
│   └── controller_test.cpp  # GoogleTest output-capture test
├── CMakeLists.txt            # C++20 targets and test configuration
├── .gitignore               # Excludes local and generated files
└── README.md
```

CMake builds `robot_core` as a **static library**. Both `Robot_Example` and `robot_tests` link to it. The `build/` directory is generated locally and is not committed.

## MuJoCo and planned work

MuJoCo is installed separately for development but is **not required to build the current Module 0 targets**. The development machines have tested the standalone MuJoCo `simulate` viewer. Future modules will add the MuJoCo C API to this C++ project and create MJCF (XML) robot models.

Planned milestones, based on the project study guide and infrastructure blueprint:

1. **Module 1:** MJCF modeling, simulation state, stepping, and a pendulum experiment.
2. **Module 2:** Feedback control and discrete PID.
3. **Module 3:** Trajectory generation and tracking.
4. **Module 4:** Sensor modeling and fault handling.
5. **Module 5:** Verification and test design.
6. **Module 6:** Telemetry and runtime measurement.
7. **Module 7:** Graph search and mobile-robot navigation.
8. **Module 8:** Release engineering and project documentation.

The immediate goal is to build and verify a reproducible pendulum simulation before expanding into mobile navigation.

## Collaboration workflow

Both contributors independently practice each module. Primary responsibility for proposing the shared implementation alternates between contributors.

- Start from an up-to-date `main` branch and create a separate feature or practice branch.
- Develop and test independently; do not push unfinished work directly to `main`.
- Compare implementations for correctness, tests, clarity, maintainability, and measured performance where appropriate.
- Use pull requests to review changes. Merge the agreed implementation into `main`, then update both local copies.
- Keep personal experiments on separate branches or outside the shared project unless deliberately included.

Example branch names: `module-1-primary` and `module-1-practice`.

## Troubleshooting

If configuration fails, ensure the required CachyOS packages are installed and retry the CMake configuration command. For test failures, run CTest with `--output-on-failure` to see the error details.

For a fresh build independent of previous CMake output, choose another build directory:

```bash
cmake -S . -B build-clean -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build-clean
ctest --test-dir build-clean --output-on-failure
```

Do not commit generated build directories, executables, or machine-specific IDE configuration.
