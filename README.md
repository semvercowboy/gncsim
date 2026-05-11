# GNC Sim

`gncsim` is a small C++17 guidance, navigation, and control simulation for a surface-launched interceptor. It can run in either translational 3DOF mode or a lightweight 6DOF mode with attitude and body-rate propagation.

## Build

The project uses CMake. The Makefile is a small wrapper around the CMake workflow.

```bash
make
```

The binary is written to:

```bash
build/bin/gncsim
```

Equivalent CMake commands:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

## Run

```bash
build/bin/gncsim --3dof
build/bin/gncsim --6dof
build/bin/gncsim --6dof --target-vel -20,5,0
build/bin/gncsim --3dof --csv telemetry.csv
build/bin/gncsim --scenario scenarios/basic_intercept.json
build/bin/gncsim --scenario scenarios/basic_intercept.json --monte-carlo 100 --seed 7
```

If no mode is provided, the simulator defaults to `--3dof`.

CLI options:

```text
--3dof                  Run translational 3DOF mode
--6dof                  Run 6DOF mode with attitude and body rates
--scenario path         Load scenario settings from a JSON file
--target-vel vx,vy,vz   Set constant target velocity in NED m/s
--csv path              Write telemetry frames to a CSV file
--monte-carlo runs      Run randomized trials and print miss-distance stats
--seed n                Set Monte Carlo random seed
```

CSV output includes interceptor position, velocity, attitude, target position, target velocity, and range.

## Scenario Files

Scenario files are simple JSON documents with flat keys. See [scenarios/basic_intercept.json](scenarios/basic_intercept.json).

Supported fields:

```json
{
  "mode": "6dof",
  "dt": 0.1,
  "burn_time": 12.0,
  "end_time": 30.0,
  "nav_constant": 3.0,
  "mass": 25.0,
  "thrust": 700.0,
  "inertia": [12.0, 50.0, 50.0],
  "initial_position": [0.0, 0.0, 0.0],
  "initial_velocity": [5.0, 3.0, -5.0],
  "initial_attitude_deg": [5.0, 35.0, 34.0],
  "target_position": [3000.0, 2000.0, -2500.0],
  "target_velocity": [-20.0, 5.0, 0.0]
}
```

CLI flags override scenario mode and target velocity when provided.

## Monte Carlo

Monte Carlo mode perturbs initial interceptor velocity, target velocity, mass, and thrust for each trial. It prints intercept count, impact count, and miss-distance min/mean/p95/max.

```bash
build/bin/gncsim --scenario scenarios/basic_intercept.json --monte-carlo 1000 --seed 42
```

## Test

```bash
cmake --build build --target gncsim_tests
ctest --test-dir build --output-on-failure
```

## Docker

The Docker image is based on Red Hat UBI 8.10. It builds and tests the simulator in a UBI build stage, then copies only the `gncsim` binary into the final UBI runtime image.

```bash
docker build -t gncsim:ubi8.10 .
docker run --rm gncsim:ubi8.10
docker run --rm gncsim:ubi8.10 --3dof
docker run --rm gncsim:ubi8.10 --6dof --target-vel -20,5,0
docker run --rm gncsim:ubi8.10 --scenario scenarios/basic_intercept.json --monte-carlo 100
```

## Dev Container

This repo includes a VS Code devcontainer based on Red Hat UBI 8.10. It installs CMake, GCC, GDB, Git, Make, OpenSSH clients, and Python 3.

Open the repo in VS Code and choose:

```text
Dev Containers: Reopen in Container
```

The container runs a Debug configure, build, and `ctest` after creation:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure
```

## Layout

```text
src/main.cpp              CLI entry point
lib/dynamics/             3DOF and 6DOF state propagation
lib/guidance/             pursuit, gravity-turn, and proportional navigation laws
lib/nav/                  simple truth-fed navigation state
lib/sim/                  scenario loop, force/moment generation, telemetry output
scenarios/                example scenario JSON files
tests/                    self-contained simulator smoke and unit tests
```

## Notes

The 6DOF model is intentionally compact. It adds Euler attitude, body rates, principal inertias, body-axis thrust, and simple moment control, but it is not a full aerodynamic coefficient database or high-fidelity flight mechanics model. The target model is a constant-velocity point target.
