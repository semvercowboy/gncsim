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
cmake --build build --target gncsim
```

## Run

```bash
build/bin/gncsim --3dof
build/bin/gncsim --6dof
```

If no mode is provided, the simulator defaults to `--3dof`.

## Docker

The Docker image is based on Red Hat UBI 8.10. It builds the simulator in a UBI build stage and copies only the `gncsim` binary into the final UBI runtime image.

```bash
docker build -t gncsim:ubi8.10 .
docker run --rm gncsim:ubi8.10
docker run --rm gncsim:ubi8.10 --3dof
docker run --rm gncsim:ubi8.10 --6dof
```

## Layout

```text
src/main.cpp              CLI entry point
lib/dynamics/             3DOF and 6DOF state propagation
lib/guidance/             pursuit, gravity-turn, and proportional navigation laws
lib/nav/                  simple truth-fed navigation state
lib/sim/                  scenario loop, force/moment generation, telemetry output
tests/                    test declarations and future test fixtures
```

## Notes

The 6DOF model is intentionally compact. It adds Euler attitude, body rates, principal inertias, body-axis thrust, and simple moment control, but it is not a full aerodynamic coefficient database or high-fidelity flight mechanics model.
