# CLAUDE.md

## What this is

DWMPC (IROS 2024, "Accelerating Model Predictive Control for Legged Robots through Distributed Optimization",
Amatucci et al., IIT DLS Lab). A whole-body MPC for quadrupeds split into subsystems (front legs, back legs)
that are solved in parallel as smaller acados OCPs and coordinated with an ADMM-like consensus on the shared
floating-base trajectory. The C++ controller is exposed to Python through pybind11 (`pydwmpc`) and driven by the
`gym-quadruped` MuJoCo environment in `example/sim_dwmpc.py`.

## Layout

- `src/dwmpc.cpp`, `include/controllers/dwmpc/dwmpc.hpp` - top-level controller: gait timer, swing trajectories
  (ndcurves Bezier), reference generation, calls the distributed solver, outputs torque/q/dq references.
- `src/distributed_solver.cpp` - consensus iterations between subsystems (`subsystems_name`, joint/contact maps
  from `config/config.yaml`), dual updates, warm start / receding horizon shift.
- `src/acadosInterface.cpp` - thin wrapper around the two generated acados solvers (`front`, `back`).
- `src/py_dwmpc.cpp` - pybind11 module `pydwmpc` (`Dwmpc`, `DoubleVector`).
- `c_generated_code/` - acados-generated C code for the front/back OCPs (Aliengo, N=15, SQP-RTI, HPIPM),
  plus prebuilt `.so` files. Regenerate for another robot with `generate_ocp.py` (needs acados Python + adam/casadi).
- `config/config.yaml` - weights, gait (trot), horizon, constraints. **The library loads it from the hard-coded
  path `/usr/include/dls2/controllers/dwmpc/config/config.yaml`**, so `make install` is required.
- `third_party/acados` - git submodule (acados @ 04c91bf); `urdf/` Aliengo/Go1/Go2 URDFs.

## Build (native)

Dependencies: CMake, GCC, Python3 dev, Eigen3, yaml-cpp, pybind11, ndcurves (`/opt/openrobots`), acados.
`CMakeLists.txt` does `add_subdirectory(third_party/acados)` and links the prebuilt solver `.so`s in
`c_generated_code/`. `cmake --install` writes to `/usr/include/dls2` and `/usr/lib/dls2/controllers/dwmpc`.
Runtime: `LD_LIBRARY_PATH=/usr/lib/dls2/controllers/dwmpc:<acados>/lib`, `PYTHONPATH=/usr/lib/dls2/controllers/dwmpc`.

## Run

`python3 example/sim_dwmpc.py` (opens MuJoCo viewer, keyboard velocity command, infinite loop).

## Docker (replication)

- `Dockerfile` (Ubuntu 22.04): robotpkg `ndcurves`, acados cloned at the submodule commit and installed into
  `third_party/acados/{include,lib}`, `docker/build_solvers.sh` rebuilds the front/back solver libraries against
  it, then DWMPC is built and installed; `gym-quadruped` pinned to commit 13044fbd9b (April 2025, matching the
  example API), `mujoco==3.3.2`. Builds with 3 parallel jobs (`JOBS` build arg). Runs as non-root user `dwmpc`.
- `docker/run_demo.py` - headless version of the example: Aliengo trot at a fixed forward command for
  `DWMPC_DEMO_SECONDS` (default 10 s), reports MPC wall time per call, distance walked, minimum base height and
  prints `[demo] RESULT: PASS|FAIL`.

```bash
docker build -t osrr/iit-dlslab__dwmpc:demo .
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/iit-dlslab__dwmpc:demo
```
