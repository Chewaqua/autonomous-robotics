# Module 3 — Native C++20 Humanoid Balance and Arm Motion

## Goal

Implement C++ trajectory generation, free-root humanoid balance, controlled right-arm motion, and real-time MuJoCo visualization. **The entire controller is calculated and executed natively**; there are no Python files, precomputed LQR gains or external controller-data CSVs.

## Main source files

| File | Purpose |
| --- | --- |
| `src/trajectory.h/.cpp` | Reusable step, ramp and sine motion generators |
| `src/humanoid_joint_controller.h/.cpp` | Earlier joint-level feedback experiments |
| `src/humanoid_lqr_native.h/.cpp` | Native two-foot reference search, feedforward motor fit, MuJoCo linearization and LQR gain generation |
| `src/discrete_lqr.h` | Eigen-based structured-doubling solution of the discrete algebraic Riccati equation |
| `src/humanoid_lqr_port_core.h` | Quintic arm trajectory, LQR control operation, bounded PD assistance |
| `src/humanoid_lqr_cpp.cpp` | Five-second trials, runtime controller generation, contact/tilt tracking, CSV output |
| `src/humanoid_win32_viewer.h/.cpp` | Native Win32/OpenGL MuJoCo live view |
| `tests/discrete_lqr_test.cpp` | Native Riccati solver checks with known control-system solutions |

## Native controller computation at every launch

1. **Read the original free-root humanoid XML.** The topology is `nq=28`, `nv=27`, `nu=21`. No fixed-base simplification or precomputed numerical files are used.
2. **Search two-foot candidate poses:** straight, soft knees, bent knees. For each pose, scan 91 root heights around the model's default, initialize MuJoCo state and reject insufficient two-foot ground contact.
3. **Compute feedforward motor inputs:** Call `mj_inverse` with zero velocities and accelerations, then solve the least-squares problem `M u ≈ qfrc_inverse` in C++ using Eigen QR. `M` maps the model's direct-joint motors to generalized forces (this model uses 21 direct joint motors; other transmissions must be handled separately). Reject motor-limit violations. Rank supported candidates by root acceleration, joint acceleration, residual force and ground normal force error.
4. **Compute full-body cost:** Call MuJoCo Jacobians `mj_jacSubtreeCom` and `mj_jacBodyCom` to weight torso COM relative to both stance feet. Add posture and velocity costs to form `Q` (54×54) and control effort cost `R` (21×21).
5. **Linearize the actual MuJoCo system:** Call `mjd_transitionFD` at the chosen standing reference. The finite-difference Jacobians are discrete-time `A` (54×54) and `B` (54×21).
6. **Compute LQR gains natively:** Solve the discrete algebraic Riccati equation in C++ using a structured-doubling iteration and Eigen matrix factorizations. Check its normalized Riccati residual. Form `K = (R + BᵀPB)⁻¹ BᵀPA` (21×54). Abort with a clear error if no valid solution is found; never load a stored matrix as a fallback.
7. **Run live simulation:** Each simulation step obtains the 27-dimensional tangent-space pose error using MuJoCo's `mj_differentiatePos`, appends 27 joint/root velocities, calculates `u = u_ref − K x_error`, adds the bounded shoulder-PD correction, applies actuator limits, then executes `mj_step`. The native OpenGL viewer draws the same C++ simulation as it executes.

### Riccati equation and solver

```text
P = Q + Aᵀ P A − Aᵀ P B (R + Bᵀ P B)⁻¹ Bᵀ P A
K = (R + Bᵀ P B)⁻¹ Bᵀ P A
```

The structured doubling algorithm initializes `G = B R⁻¹ Bᵀ`, `H = Q` and `Ak = A`, then repeatedly doubles the effective horizon. Matrix solves use Eigen rather than explicit inverses. It checks that the returned `P` satisfies the Riccati equation; tests include a scalar unstable system, double integrator and invalid control penalty.

### Arm control schedule

| Simulated time | State |
| --- | --- |
| 0–1 s | Stand |
| 1–2 s | Raise right shoulder smoothly by 0.35 rad |
| 2–3 s | Hold |
| 3–4 s | Lower smoothly |
| 4–5 s | Stand |

A bounded additional shoulder PD term improves movement without replacing whole-body LQR. A separate trial applies a brief +15 N world-X torso push while holding the arm.

## Build, test and run

Install native Eigen headers using the existing vcpkg installation:

```powershell
C:\dev\vcpkg\vcpkg.exe install eigen3:x64-windows
$env:PATH = "C:\dev\mujoco-4.1.0\bin;$env:PATH"
cmake -S . -B build-mujoco4 -G "Visual Studio 17 2022" -A x64 `
  -DMUJOCO_ROOT="C:/dev/mujoco-4.1.0" `
  -DCMAKE_TOOLCHAIN_FILE="C:/dev/vcpkg/scripts/buildsystems/vcpkg.cmake"
cmake --build build-mujoco4 --config Debug
ctest --test-dir build-mujoco4 -C Debug --output-on-failure
.\build-mujoco4\Debug\humanoid_lqr_cpp.exe .\models\humanoid.xml --live
```

The three C++ generated CSV files contain state, arm tracking, torso tilt and contacts. They are simulation outputs, **not precomputed controller inputs**.

## Verification and limitations

- Native Riccati math has been compiled locally with C++20 and checked on a double-integrator example. The **full MuJoCo-dependent Windows build and trajectory are not yet verified** for this revision.
- Previously observed standing and arm movement used the same control *method* with externally computed parameters; those prior numerical results must **not** be represented as validation of this newly computed native controller.
- The two-foot reference search previously failed a strict static-equilibrium screen. Its native counterpart reports this result honestly rather than claiming the reference is a perfect static equilibrium.
- The Riccati solver checks its algebraic residual. Stability and controllability of an actual contact-rich humanoid still require closed-loop simulation checks.

## Interview notes

- **Why LQR?** It combines many coupled joint and root states into control corrections while penalizing command effort.
- **Why compute a reference first?** The local linear model and feedback gains depend on the operating pose and feedforward forces.
- **Why does `nq` differ from `nv`?** The free root stores an orientation quaternion; state error must use the 27-dimensional tangent representation.
- **Why use `mjd_transitionFD`?** To build local discrete-time dynamics directly from MuJoCo's nonlinear simulation around the reference state.
- **Why Eigen?** It supplies robust dense QR, LDLT and matrix operations without writing fragile low-level linear algebra.
- **What does the Riccati residual check establish?** That the computed solution approximately satisfies the discrete optimal-control equation; it does not by itself prove the robot will remain balanced.
- **What is generated versus loaded?** The XML model and source code are loaded; the stance, control reference, Jacobians, LQR gains and simulation telemetry are generated at runtime in C++.
