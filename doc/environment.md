# Development environment

- OS: CachyOS
- Architecture: x86_64
- C++ compiler: Clang 23.1.4
- CMake: 4.4.5
- Ninja: 1.13.2
- MuJoCo: 3.17.0
- GoogleTest: v1.17.0
- MuJoCo installation: ~/libraries/mujoco-3.17.0
- Working branch: m1-d

## Verified commands

Run these commands from the project root.

Configure:

```bash
cmake -S . -B build-module1 -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_COMPILER=/usr/bin/clang++ -DMUJOCO_ROOT="$HOME/libraries/mujoco-3.17.0"
```

Build:

```bash
cmake --build build-module1
```

Test:

```bash
ctest --test-dir build-module1 --output-on-failure
```

All four tests passed.

Run the application:

```bash
./build-module1/robot_simulator
```

The application reported an initial simulation time of 0 and a final simulation
time of 2 after 1,000 steps.
