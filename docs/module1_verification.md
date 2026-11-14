# Module 1 — Final Verification

## Environment

- Operating system: CachyOS Linux
- Programming language: C++20
- Build system: CMake with Ninja
- MuJoCo version: 3.16.0
- Testing framework: GoogleTest and CTest
- Compiler: GNU C++ 16.2.1

## Fresh Build

To verify that the project could compile without relying on previous build artifacts, I created a separate build directory named `build-verification`.

**Commands used:**

```bash
cmake -S . -B build-verification -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build-verification
```

**Expected Result:** CMake configures the project, and Ninja compiles all targets without errors.

**Actual Result:** CMake successfully configured and generated the build files. Ninja completed all 18 build steps without errors.

An initial CMake warning occurred because I used an unnecessary backslash in the command. I corrected the command and configured the project successfully.

## Automated Testing

**Command used:**

```bash
ctest --test-dir build-verification --output-on-failure
```

**Expected Result:** All six registered tests pass.

**Actual Result:** All six tests passed with zero failures.

The tests covered controller output, pendulum simulation time, repeatability, finite numerical states, missing model files, and invalid MJCF files.

Total CTest execution time: 0.08 seconds.

## Pendulum Simulation

**Command used:**

```bash
./build-verification/pendulum_sim
```

**Simulation parameters:**

- Initial joint angle: 0.5 radians
- Initial angular velocity: 0 radians per second
- Timestep: 0.002 seconds
- Simulation steps: 2,500 per run
- Expected duration: 5 seconds per run

**Expected Result:** Both simulations complete five seconds and produce matching final states after resetting the initial conditions.

**Actual Result:**

| Parameter | Run 1 | Run 2 |
|---|---|---|
| Final time | 5 s | 5 s |
| Final angle | -0.360356 rad | -0.360356 rad |
| Final angular velocity | 1.13782 rad/s | 1.13782 rad/s |

Both runs produced matching displayed final states, demonstrating repeatability.

## Model Inspection

**Command used:**

```bash
./build-verification/model_inspector
```

The inspector reported two bodies, one hinge joint, two geometries, one position coordinate, and one velocity coordinate.

The rotating body's total mass was 0.5 kg, with a center of mass at (0, 0, -0.82) meters.

The principal moments of inertia were approximately (0.0228646, 0.0228646, 0.00106865) kg·m².

The hinge axis was (0, 1, 0), damping was 0, gravity was (0, 0, -9.81) m/s², and the configured timestep was 0.002 seconds.

These results were consistent with the intended baseline pendulum configuration.

## Known Issues and Considerations

An initial CMake command produced a warning because of incorrect use of a backslash. The corrected command completed successfully.

The current project references a local MuJoCo installation under the user's home directory. Another developer needs a compatible MuJoCo installation and the appropriate CMake configuration to reproduce the build.

No build failures or automated test failures were observed during final verification.

## Conclusion

Module 1 passed its fresh-build, regression-testing, simulation-repeatability, numerical-validity, and model-inspection checks. The project is ready for implementation review and comparison with the teammate's branch.
