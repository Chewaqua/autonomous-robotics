# Pendulum model notes

## Parent body

The pendulum body's parent is the fixed world body, represented by
<worldbody>. Its position is therefore specified relative to the world.

## Initial body origin

The attribute pos="0 0 1" places the pendulum body's origin at world
coordinates (0, 0, 1), in metres.

This origin is a reference point for the body's local coordinate frame;
it is not necessarily the body's centre of mass.

## Local versus world coordinates

The capsule endpoint (0, 0, -0.5) is measured relative to the pendulum
body's origin, not directly from the world origin.

Initially, the body's axes align with the world axes. We therefore add
the body's world position to the endpoint's local position:

World endpoint = (0, 0, 1) + (0, 0, -0.5)
               = (0, 0, 0.5) metres

The endpoint is initially 0.5 metres above world height zero.

## Section B: hierarchy and physical meaning

The existing XML is retained unchanged. The hierarchy is `world` (body ID 0,
fixed) → `pendulum` (body ID 1). A body defines a rigid local coordinate frame;
its attached geometry moves with it. The hinge permits one rotational degree
of freedom about local +Y through the pendulum origin. A geom describes shape
and can supply visual appearance, collision shape, and inferred inertial
properties. Mass measures resistance to translation; inertia describes resistance
to rotation about the centre of mass, depending on the rotation axis.

The single unnamed capsule (geom ID 0) joins local endpoints `(0,0,0)` and
`(0,0,-0.5)`, with radius 0.04 m. These are capsule centreline endpoints;
the rounded surface extends beyond them. Its explicit mass is 1 kg. There is
no explicit `<inertial>` element: the compiler infers body centre of mass and
inertia from this capsule, including its rounded ends. The mass attribute
sets total mass instead of using default density to determine it.

At the initial zero hinge angle, local axes align with world axes. The centre
of mass is world `(0,0,0.75)` m, the hinge is world `(0,0,1)` m, and the second
centreline endpoint is world `(0,0,0.5)` m, as described above. During motion,
body-local coordinates stay attached to the pendulum; world coordinates require
rotation about the hinge as well as translation. The hinge's local +Y axis is
initially world +Y (and stays so for this single-axis rotation).

The same capsule supplies the rendered pendulum shape if a viewer is used.
Rendering is separate from collision detection: its effective `contype=1` and
`conaffinity=1` permit collision with compatible other geoms. This scene has
only one geom, no floor, and no other collision partner. Consequently no contact
pair can occur, even though gravity exists and collision masks are enabled.
The world body itself is not a floor or collision surface.

## Effective model inventory

Values below were read from the loaded `mjModel` using `model_inventory`, not
estimated from a rod formula. Units follow MuJoCo's consistent SI convention
for this model (metres, kilograms, seconds, radians); MuJoCo does not enforce
physical unit labels. XML angles default to degrees, but compiled hinge states
and angular limits use radians.

| Property | Effective value and frame/units | Source |
| --- | --- | --- |
| World body mass / local COM | 0 kg / `(0,0,0)` m | Fixed world bookkeeping defaults; not a dynamic mass |
| World principal inertia / frame | `(0,0,0)` kg·m²; identity quaternion | Fixed world bookkeeping defaults |
| Pendulum body position | `(0,0,1)` m relative to world | Explicit XML |
| Pendulum mass | 1 kg | Explicit geom mass, compiled into body mass |
| Pendulum local COM (`body_ipos`) | `(0,0,-0.25)` m in body frame | Inferred from capsule |
| Principal moments (`body_inertia`) | `(0.0259954216867,0.0259954216867,0.000784578313253)` kg·m² | Inferred from capsule |
| Inertia reference frame | Origin at local COM; `body_iquat=(1,0,0,0)` wxyz, so principal axes align with body axes | Compiled inferred inertial frame; diagonal moments are about COM, not hinge |
| Hinge axis (`jnt_axis`) | `(0,1,0)` unit vector in pendulum body frame | Explicit XML |
| Hinge position (`jnt_pos`) | `(0,0,0)` m in pendulum body frame; initially world `(0,0,1)` m | Default joint position |
| Hinge limits | Disabled (`jnt_limited=0`); stored `jnt_range=(0,0)` rad is inactive | No range/limited specified; compiler defaults do not constrain the hinge |
| Joint damping (`dof_damping`) | 0 N·m·s/rad | Default; no damping specified |
| Gravity (`opt.gravity`) | `(0,0,-9.81)` m/s² in world frame | Default; not specified in XML |
| Timestep (`opt.timestep`) | 0.002 s | Explicit XML |
| Capsule collision masks | `contype=1`, `conaffinity=1` (unitless) | Defaults |

## Joint identity and state addresses

Observed dimensions: `nq=1`, `nv=1`, `njnt=1`, `nu=0`, `nsensor=0`.
`mj_name2id(model, mjOBJ_JOINT, "hinge")` resolves ID 0. Its type is
`mjJNT_HINGE` (numeric enum value 3), `jnt_qposadr=0`, and `jnt_dofadr=0`.
Fresh `mjData` has `qpos[0]=0` rad (hinge angle) and `qvel[0]=0` rad/s
(angular velocity). These observations precede any stepping.

A joint ID indexes joint metadata. State addresses index packed position and
velocity arrays: they happen to be zero here but are not interchangeable with
joint IDs. For example, a free joint consumes seven position entries and six
velocity entries. The reusable `checkedHingeId` function resolves the name,
checks the ID before indexing, verifies the hinge type, and validates both scalar
state addresses. `writeModelInventory` uses that function before reading state.

## Actuators, sensors, and scope

An actuator could apply a controlled generalized force, such as torque at this
hinge, with inputs in `mjData::ctrl`. None is defined, so `nu=0`; no controller
has been added. A sensor could explicitly output a joint angle, velocity, or
other configured measurement through `mjData::sensordata`. None is defined,
so `nsensor=0`. Reading `qpos` or `qvel` directly accesses simulator state and
does not require a sensor element or create sensor outputs. This section adds
no actuators, sensors, initial-condition experiments, logging runs, reset/replay,
or parameter sweeps.

## Reproduction and observed verification

Run from `/home/derecks/projects/autonomous-robotics` on branch `m1-d`:

```bash
cmake -S . -B build-section-b -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_COMPILER=/usr/bin/clang++ -DMUJOCO_ROOT=/home/derecks/libraries/mujoco-3.17.0 -DFETCHCONTENT_SOURCE_DIR_GOOGLETEST=/home/derecks/projects/autonomous-robotics/build-module1/_deps/googletest-src
cmake --build build-section-b
ctest --test-dir build-section-b --output-on-failure
./build-section-b/model_inventory
./build-section-b/robot_simulator
git diff --check
```

On 2026-11-08: configured and built in the fresh `build-section-b` directory
with Clang 23.1.4, C++20, Ninja, and the requested MuJoCo installation. The first
configure without the FetchContent source override failed because GitHub DNS
could not resolve. An attempted cache override under `build-section-a-final`
also failed because that source directory was absent. The successful command
above uses the existing `build-module1` GoogleTest checkout, whose exact tag was
verified with `git describe --tags --exact-match` as `v1.17.0`. It builds new
objects in `build-section-b`; no prior binary is reused. For a machine with
network access, omit the source override to fetch the CMake-pinned version.

Build succeeded; GoogleTest emitted one third-party char8_t/char32_t conversion
warning. All **8/8 tests passed**, including the original five and three new
checks for dimensions/named hinge/state addresses, physical properties, and
rejection of missing/non-hinge/invalid-address inputs. Physical numeric checks
use tolerances. The inventory command exited successfully and produced the
values above. The unchanged application smoke test exited successfully and
reported initial time 0, final time 2 after its existing 1,000 steps.
`git diff --check` passed.

B1: reviewed and retained XML. B2–B4: documented hierarchy, geometry roles,
coordinates, and compiled inventory; inventory executed. B5: implemented guarded
inspection and focused tests; full suite and smoke test executed successfully.
B6: documented actuator/sensor roles without adding either. No unresolved
Section B implementation issue remains; fetching GoogleTest directly was not
verified because network DNS was unavailable. The existing uncommitted notes
were retained above and extended. Section C has not been started.
