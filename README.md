# Autonomous Robotics Simulation

**C++20 · MuJoCo 4.1.0 · Eigen · CMake · GoogleTest · Windows/OpenGL**

A modular robotics project that progressed from basic simulation and joint feedback control to a **free-root humanoid** performing a five-second standing and right-arm motion sequence. The Module 3 demonstration uses a native **Linear Quadratic Regulator (LQR)** for coordinated whole-body feedback, bounded **PD assistance** for the shoulder, and a **Win32/OpenGL MuJoCo viewer** that renders the C++ simulation as it runs.

The project is **C++-only**: no Python interpreter or precomputed LQR gain files are needed. The program calculates the standing reference and LQR feedback matrix at startup using MuJoCo dynamics and Eigen.

## Features

- **Module 1 — Simulation foundations:** MuJoCo model loading, pendulum experiments, CMake builds, numerical-state checks, and repeatability tests.
- **Module 2 — Feedback control:** P, PI, and PID controllers; motor-driven pendulum; actuator and controller safety checks.
- **Module 3 — Humanoid control:** Reusable trajectories and joint-control utilities; a two-foot standing-reference search; inverse-dynamics feedforward estimation; MuJoCo dynamics linearization; a native discrete Riccati solver; LQR whole-body feedback; bounded right-shoulder PD assistance; and a live native Windows viewer.

### Module 3 demonstration

| Simulation time | Behavior |
| --- | --- |
| 0–1 s | Stand on both feet |
| 1–2 s | Smoothly raise the right shoulder by a commanded 0.35 rad |
| 2–3 s | Hold the arm position |
| 3–4 s | Smoothly return the arm |
| 4–5 s | Resume the original standing pose |

The executable runs three trials: standing, arm raise–hold–return, and arm motion with a **15 N horizontal torso disturbance** applied briefly during the hold phase. The native viewer displays the arm trial; the other trials run without graphics.

## Requirements

- Windows with **Visual Studio 2022 C++ Build Tools** (MSVC, Windows SDK)
- **CMake 3.20+**
- **MuJoCo 4.1.0** C/C++ distribution (examples below assume `C:\dev\mujoco-4.1.0`)
- **vcpkg** with GoogleTest and Eigen 3 (examples assume `C:\dev\vcpkg`)
- C++20 compiler; optional **Ninja** for the alternative build

Install dependencies if not already installed:

```powershell
C:\dev\vcpkg\vcpkg.exe install eigen3:x64-windows gtest:x64-windows
```

## Build and test — Visual Studio generator (Windows PowerShell)

Run these commands from the repository root. Adjust the installation paths if necessary.

```powershell
$env:PATH = "C:\dev\mujoco-4.1.0\bin;$env:PATH"

cmake -S . -B build-mujoco4 `
  -G "Visual Studio 17 2022" -A x64 `
  -DMUJOCO_ROOT="C:/dev/mujoco-4.1.0" `
  -DCMAKE_TOOLCHAIN_FILE="C:/dev/vcpkg/scripts/buildsystems/vcpkg.cmake"

cmake --build build-mujoco4 --config Debug
ctest --test-dir build-mujoco4 -C Debug --output-on-failure
```

The current test source includes **97 earlier test cases plus 3 native Riccati-solver tests** (100 expected when discovered). Check the output of `ctest` on your machine for the actual pass count.

### Run the native C++ live simulation

```powershell
.\build-mujoco4\Debug\humanoid_lqr_cpp.exe .\models\humanoid.xml --live
```

The C++ program computes its standing reference and LQR gains before the simulation runs. The live window shows the arm-movement trial. **Close the window or press Esc after the sequence finishes** to let the final headless push trial and result summary complete. Drag the mouse to rotate the camera and use the scroll wheel to zoom.

### Run the same trials headlessly

```powershell
.\build-mujoco4\Debug\humanoid_lqr_cpp.exe .\models\humanoid.xml
```

The executable writes these C++-generated CSV logs into the current working directory (ignored by Git):

- `humanoid_cpp_stand_baseline.csv`
- `humanoid_cpp_raise_hold_return.csv`
- `humanoid_cpp_arm_push_headless.csv`

Its terminal output includes fall/contact/saturation information and upright/visible-arm acceptance screens. A completed trial is not the same as passing every strict tracking or equilibrium criterion.

## Optional Ninja build

Run from a **Visual Studio Developer PowerShell** so MSVC is on `PATH`. Install Ninja first if necessary.

```powershell
$env:PATH = "C:\dev\mujoco-4.1.0\bin;$env:PATH"

cmake -S . -B build-ninja -G Ninja -DCMAKE_BUILD_TYPE=Debug `
  -DMUJOCO_ROOT="C:/dev/mujoco-4.1.0" `
  -DCMAKE_TOOLCHAIN_FILE="C:/dev/vcpkg/scripts/buildsystems/vcpkg.cmake"

cmake --build build-ninja
ctest --test-dir build-ninja --output-on-failure
.\build-ninja\humanoid_lqr_cpp.exe .\models\humanoid.xml --live
```

Use separate directories for the Visual Studio and Ninja generators; do not reuse the same build cache.

## How the humanoid controller works

1. **Find a standing reference:** Try straight, soft-knee, and bent-knee poses at candidate root heights. Check both feet for load-bearing contact and reject out-of-range motor commands.
2. **Estimate feedforward control:** Use MuJoCo inverse dynamics and Eigen least-squares fitting for the model's 21 joint motors.
3. **Build a local linear model:** Use MuJoCo's `mjd_transitionFD` to calculate discrete dynamics matrices around the selected reference.
4. **Calculate LQR feedback:** Use Eigen and the project’s C++ discrete Riccati solver to generate a **21 × 54** gain matrix at startup; there is no stored-gain fallback.
5. **Run feedback and trajectory control:** Calculate tangent-space pose error using `mj_differentiatePos`, add velocity feedback, apply LQR and a bounded shoulder PD correction, respect actuator limits, and step MuJoCo physics.
6. **Render and log:** Show the simulation in the native Windows viewer and save trial metrics as CSV files.

The original free-root humanoid model is in `models/humanoid.xml` (`nq=28`, `nv=27`, `nu=21`).

## Repository layout

```text
.
├── CMakeLists.txt
├── README.md
├── .gitignore
├── docs/
│   ├── module1.md
│   ├── module2.md
│   ├── module3.md
│   └── model_physics_experiments.md
├── models/
├── src/
│   ├── discrete_lqr.h
│   ├── humanoid_lqr_native.h/.cpp
│   ├── humanoid_lqr_cpp.cpp
│   ├── humanoid_win32_viewer.h/.cpp
│   ├── humanoid_lqr_port_core.h
│   ├── trajectory.h/.cpp
│   └── ...earlier module controllers and demos
└── tests/
    ├── discrete_lqr_test.cpp
    └── ...other controller and simulation tests
```

Start with [`docs/module3.md`](docs/module3.md) for the detailed native humanoid implementation, or [`docs/module1.md`](docs/module1.md) and [`docs/module2.md`](docs/module2.md) for earlier work.

## Current scope and limitations

The Windows C++ application has been reported working in the local development environment. **That report is not a promise that a fresh machine or all configurations will behave identically.** The humanoid demonstration is local to its computed standing pose and tested disturbances; it is not a walking or autonomous-navigation controller. Accurate shoulder setpoint tracking and strict static-equilibrium verification remain separate engineering goals. The A* pathfinding paper discussed during the project is background for possible future navigation work, **not an implemented feature**.

**Next steps:** confirm results on a clean checkout, record native C++ performance metrics, improve shoulder tracking and disturbance robustness, and explore locomotion or navigation in later modules.
