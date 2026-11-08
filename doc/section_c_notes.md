# Module 1 Section C: headless free response and reset/replay

Implemented and verified on 2026-11-08 in `/home/derecks/projects/autonomous-robotics`,
branch `m1-d`, with C++20, Clang 23.1.4, Ninja, and MuJoCo 3.17.0.
Section D is not implemented. No parameter experiments, controller, viewer,
actuators, or sensors were added. Nothing was committed or pushed.

## C1–C8 status and evidence

| Requirement | Status | Evidence |
| --- | --- | --- |
| C1: model/state distinction | Complete | Explanation below; existing inventory remains unchanged and was run. |
| C2: deliberate initial conditions | Complete | `InitialState` defaults to 0.3 rad and 0 rad/s; `resetSimulation` resolves `hinge` using `checkedHingeId` and uses its separate qpos/qvel addresses. Initial-state test and CSV confirm values. |
| C3: headless free response | Complete | `simulate` in `robotics_core` uses `mj_step`; `free_response` runs it without active control. Existing 1,000-step smoke executable and test are unchanged and passed. |
| C4: CSV logging | Complete | Header includes units; initial state and every subsequent step recorded with round-trip precision. CSV test verifies every row and open/write failures. Parent directories are created; build/output files are ignored. |
| C5: five simulated seconds | Complete | Duration/timestep validation yields 2,500 steps at 0.002 s; actual CSV has 2,501 samples ending at 4.9999999999996714 s. Non-integral ratios are rejected. |
| C6: explicit reset | Complete | `mj_resetData`, restore hinge state, then `mj_forward`; test checks time, applied force, warmstart, warning counters, and same data pointer after stepping/reset. |
| C7: reset/replay | Complete | Executable and test reset the same `mjData`, repeat five seconds, and compare all three fields of all samples at explicit tolerances. |
| C8: errors/numerical health | Complete | Existing loader/allocation checks retained; invalid settings, nonfinite state, warning counters, and time discontinuities rejected. Recovery test uses a finite but excessive velocity. Executable reports exceptions and returns 1; `/dev/full` run confirmed write failure exit status. |

## Files and scope

Added:

- `include/robotics/simulation.hpp`: small public API, initial-state/sample structs,
  trace alias, and replay tolerances.
- `src/simulation.cpp`: duration validation, reset, stepping, finite/warning/time
  checks, full-trace comparison, and CSV writing.
- `src/free_response.cpp`: thin executable loading the baseline model, allocating
  one data object, running/resetting/replaying it, comparing traces, and logging.
- `tests/simulation_test.cpp`: seven focused tests through the reusable API.
- `doc/section_c_notes.md`: this walkthrough, evidence, and reproduction guide.

Modified:

- `CMakeLists.txt`: adds simulation source to `robotics_core`, the `free_response`
  executable, and simulation tests to the existing GoogleTest executable.
- `.gitignore`: ignores `/output/` and routine `*.csv` traces; existing build ignores
  already cover `build-section-c`.

Pre-existing uncommitted work: `include/robotics/model_inspection.hpp` already
had a removed comment/extra blank line. It was preserved untouched. The model,
loader, RAII owners, inspection implementation, inventory executable, original
main, and all eight existing tests were left unchanged. Older Section B notes
record their historical scope; their statement that C had not started refers to
that earlier verification, not the present status.

## Model information versus state (C1)

`mjModel` holds the compiled system description: body masses/inertias, hierarchy,
joint types and state addresses, geometry, gravity, and solver/timestep options.
It is mostly fixed during this experiment, though MuJoCo permits some model
fields to be changed by a caller. One model can support multiple data instances.

`mjData` holds changing runtime state: simulation time, generalized positions
(`qpos`), velocities (`qvel`), accelerations, applied forces, solver warmstart,
warning statistics, and derived quantities such as world body positions. Reading
angle/velocity directly does not require a sensor. The joint ID identifies
metadata; `jnt_qposadr` and `jnt_dofadr` identify packed state entries and must
not be replaced with an assumed joint ID or zero index in the simulation code.

## Walkthrough and physical meaning

1. `loadModel("models/pendulum.xml")` retains the existing XML error diagnostics
   and returns `ModelOwner`. The experiment verifies `nu == 0`.
2. `mj_makeData` allocates one `DataOwner`; null allocation raises a useful error.
   Model ownership is declared first, so data is destroyed before its model.
3. `resetSimulation` validates initial conditions and timestep, resolves the
   named hinge with the checked inspection helper, calls `mj_resetData`, and
   restores the requested scalar angle/velocity at the model-provided addresses.
4. `mj_forward` recalculates forward dynamics and derived world positions,
   velocities, and accelerations for this restored state without integrating
   time. Merely assigning qpos/qvel leaves derived fields stale. Reset restores
   time and other runtime state to defaults instead of carrying applied forces,
   solver history, and warnings from the previous run. Other joints, if present,
   retain model reset defaults; this baseline has only one hinge.
5. `simulate` validates the duration/timestep ratio, reads and checks the initial
   state, then calls `mj_step` and records each resulting state. It does not reset
   implicitly, making the explicit reset operation visible at the call sites.
6. Reset the **same data object**, run again with the same model/initial state,
   and compare the complete traces. No second data allocation substitutes for
   this reset test. Write the first trace only after replay succeeds.
7. Create parent directories, write/check/close the CSV, and report success.
   Exceptions propagate to the entry point, which prints the reason and exits 1.
   RAII releases both data and model on success or failure.

The baseline is 0.3 rad (about 17.2 degrees) from the downward equilibrium, with
0 rad/s angular velocity. Gravity then provides a restoring torque; a nonzero
angle creates observable motion even though no actuator drives the system.
The model has no joint damping and no collision partner, so this is an unforced
pendulum response, not a controlled trajectory. Numerical integration can still
introduce energy error; exact analytic conservation is not asserted.

| Setting | Value |
| --- | --- |
| Hinge initial angle | 0.3 rad |
| Hinge initial angular velocity | 0 rad/s |
| Initial simulation time | 0 s |
| Timestep | `model->opt.timestep`, currently 0.002 s |
| Requested duration per run | 5 s of simulation time |
| Integration steps per run | 2,500 |
| Logging cadence | Initial state, then every integration step including final state |
| Samples per run | 2,501 (plus one CSV header line) |
| CSV columns | `time_s,angle_rad,angular_velocity_rad_s` |

No wall-clock timing determines when the simulation stops. `simulationStepCount`
requires positive finite duration and timestep. It rounds the ratio to the
nearest integer only when the discrepancy is at most
`32 * double_epsilon * max(1, abs(duration/timestep))`, to absorb binary floating
representation error. A ratio such as `0.003/0.002` is rejected rather than
silently rounded to a different duration. Ratios with zero steps, overflow, or
unrepresentable step counts are rejected; impossible trace sizes/allocation
failures also propagate. Accumulated simulation time need not print as exactly
5 in full precision even for an integral step count.

## Numerical health and replay tolerances

Every sample, including initial/final, checks time and **all** qpos/qvel entries
for finite values. Every MuJoCo warning counter is checked; any nonzero counter
is an error reporting sample index, warning index, count, and last information.
This conservative policy also rejects pre-existing warnings when continuing a
run. Reset clears old counters before the new initial-state check.

Finite qpos/qvel alone are insufficient: MuJoCo may detect excessive values or
bad accelerations and automatically recover/reset the state. Warning checks
catch this even if recovery leaves finite values. A finite `1e20` velocity test
exercises actual MuJoCo numerical recovery. Time is also compared with
`start + step*timestep`; deviations larger than
`128 * double_epsilon * max(1, abs(expected_time)) * max(1, step)` are rejected
as possible recovery. This permits accumulated addition roundoff while catching
large discontinuities. The successful baseline produces no warnings.

Replay uses absolute tolerances of **1e-12 s**, **1e-12 rad**, and
**1e-12 rad/s** independently at every sample. These strict tolerances are
appropriate for two repeats in one process using the same double-precision
MuJoCo build/model, while allowing tiny arithmetic discrepancies rather than
requiring bitwise equality. This is a repeatability test, not an estimate of
physical accuracy or a cross-platform reproducibility guarantee. Nonfinite
trace values fail comparison. CSV uses the classic locale and
`double::max_digits10` (17 significant digits here), permitting round-trip
reconstruction without CSV rounding masking differences.

Installed API declarations were checked in
`/home/derecks/libraries/mujoco-3.17.0/include/mujoco/mujoco.h` (`mj_step`,
`mj_resetData`, `mj_forward`), `mjdata.h` (warning statistics), and `mjtype.h`
(warning enum, including BADQPOS/BADQVEL/BADQACC/BADCTRL).

## New tests and what they prove

All are in the `FreeResponse` suite and use production reset/simulation code:

| Test | Evidence |
| --- | --- |
| `AppliesRequestedInitialStateAndDerivedPosition` | Requested 0.3 rad and nonzero 0.7 rad/s are applied through hinge addresses; time is zero and world COM agrees with the rotated position, proving derived state was updated. |
| `ResetRestoresSameDataAndRuntimeState` | After stepping and dirtying runtime fields, reset restores baseline/time and clears applied force, warmstart and warning count; data pointer stays identical. |
| `FiveSecondsHasExpectedSamplesAndFiniteStates` | Exactly 2,501 samples, correct initial state, final time within 1e-10 s of five seconds, actual motion, and finite time/angle/velocity at every sample. |
| `ResetReplayMatchesEntireTraceAndDetectsMismatch` | Same-data reset/replay passes; deliberate changes to each of the three fields at an intermediate sample and a length mismatch fail. |
| `RejectsInvalidSettingsAndInitialConditions` | Rejects zero/negative/nonfinite duration/timestep, fractional and overflowing ratios, nonfinite initial conditions, and invalid settings through reset/simulate. |
| `RejectsNonfiniteStatesAndWarningsEvenWithFiniteState` | Rejects nonfinite time/qpos/qvel, a warning with finite state, and actual MuJoCo recovery from excessive finite velocity. |
| `CsvContainsHeaderAndAllSamplesAtRoundTripPrecision` | Writes five-second trace, checks header and parses/compares every row (including initial/final); rejects invalid parent/open paths and `/dev/full` write/close failure when available. |

The original eight tests remain present and pass, including the 1,000-step test.
Test-generated CSV files live under ignored `output/tests/`.

## Exact commands and actual results

Run from the project root. These commands build in the new `build-section-c`
directory and chain dependent stages so failures cannot execute stale binaries:

```bash
cd /home/derecks/projects/autonomous-robotics
git -C build-module1/_deps/googletest-src describe --tags --exact-match && \
cmake -S . -B build-section-c -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_COMPILER=/usr/bin/clang++ \
  -DMUJOCO_ROOT=/home/derecks/libraries/mujoco-3.17.0 \
  -DFETCHCONTENT_SOURCE_DIR_GOOGLETEST=/home/derecks/projects/autonomous-robotics/build-module1/_deps/googletest-src && \
cmake --build build-section-c && \
ctest --test-dir build-section-c --output-on-failure && \
./build-section-c/model_inventory && \
./build-section-c/robot_simulator && \
./build-section-c/free_response
```

Actual results: exact GoogleTest tag `v1.17.0`; configure/build succeeded in the
fresh directory; **15/15 tests passed** (0.11 s reported by CTest). A pre-existing
third-party GoogleTest char8_t-to-char32_t conversion warning appeared; no
project compilation failure occurred. Inventory exited 0 and showed
`nq=1 nv=1 njnt=1 nu=0 nsensor=0`, hinge addresses both 0, timestep 0.002 s,
damping 0 and gravity -9.81 m/s². Smoke executable exited 0, initial time 0,
final time 2 after its unchanged 1,000 steps. `free_response` exited 0:

```text
Initial angle: 0.3 rad; angular velocity: 0 rad/s
Steps: 2500; samples: 2501; final simulation time: 5 s
Reset/replay matched; CSV: output/section_c.csv
```

Network workaround: the repository's prior verification recorded unavailable
GitHub DNS. An additional `git ls-remote https://github.com/google/googletest.git
refs/tags/v1.17.0` during this work exited 128 with `Could not resolve host:
github.com`. The exact pinned existing source checkout was therefore reused via
the FetchContent override above; objects and executables were built freshly.
With network access, the override can be omitted to fetch the pinned tag.

Independent CSV inspection actually executed:

```bash
python3 - <<'PY'
import csv, math
with open('output/section_c.csv') as f:
    assert f.readline().strip() == 'time_s,angle_rad,angular_velocity_rad_s'
    rows = list(csv.reader(f))
assert len(rows) == 2501
assert list(map(float, rows[0])) == [0, 0.3, 0]
assert abs(float(rows[-1][0]) - 5) < 1e-10
assert all(math.isfinite(float(x)) for row in rows for x in row)
print('CSV verified:', len(rows), 'samples')
PY
```

All assertions passed. `./build-section-c/free_response /dev/full` printed
`Free-response experiment failed: Cannot write/close CSV: /dev/full` and returned
1, as intended. `git diff --check` passed. `git check-ignore
output/section_c.csv build-section-c/CMakeCache.txt` confirmed both are ignored.

## CSV location and real rows

Default: `output/section_c.csv`, relative to the project-root working directory.
The executable creates `output/` as needed and overwrites that file on subsequent
successful runs. Optionally choose another destination:
`./build-section-c/free_response output/my_trace.csv`.

Header, first three samples, and last three samples from the verified file:

```csv
time_s,angle_rad,angular_velocity_rad_s
0,0.29999999999999999,0
0.002,0.29996724064169544,-0.016379679152271343
0.0040000000000000001,0.29990172539438875,-0.032757623653341464
4.9959999999996718,0.15584632286717873,-1.3387631894161527
4.9979999999996716,0.15315159027478648,-1.3473662961961328
4.9999999999996714,0.15043994663033247,-1.355821822227
```

## Limitations and tutor handoff

Section C has no known outstanding requirement. The reusable API expects data
allocated for the supplied model, with that model outliving data; it does not
install or manage global MuJoCo callbacks. The baseline process installs none.
Traces are kept in memory for simple full replay comparison; this is appropriate
for 2,501 samples, not a streaming logger for arbitrarily large runs. CSV writes
are checked but not atomic; a write failure may leave a partial output file.
Use the project root as the working directory for relative model paths.
Cross-platform determinism, physical accuracy, energy conservation, and
parameter studies are not established by these tests. GoogleTest network fetch
remains unavailable in this environment; the exact pinned checkout works.

For review: Section C adds reusable reset/step/log/compare functions and one thin
experiment executable. Run the chained commands above, then inspect
`output/section_c.csv`. All eight old tests and seven new tests passed, and both
the original smoke run and new five-second reset/replay ran successfully.
Section D remains unstarted, as requested.
