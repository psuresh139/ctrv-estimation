# CTRV Lab

**Latest desktop review** · [Driving time and yaw after GPS recovery](ITERATION6.md) · [Figure](results/iteration6/overview.png) · [Fresh pairs](results/iteration6/fresh/runs.csv)

**Round five** · [Tracking and elapsed time after GPS return](ITERATION5.md) · [Figure](results/iteration5/comparison.png) · [Matched outcomes](results/iteration5/validation/summary.csv)

**Round four** · [Adaptive bias, GPS return and yaw](ITERATION4.md) · [Figure](results/iteration4/overview.png) · [Matched outcomes](results/iteration4/summary.csv)

**Round three** · [Speed bias, steering and slip](ITERATION3.md) · [Figure](results/iteration3/overview.png) · [Audited comparisons](results/iteration3/summary.csv)

**Round two** · [Startup, stall recovery, wheel faults and CUDA feedback](ITERATION2.md) · [Figure](results/iteration2/overview.png) · [32 audited routes](results/iteration2/runs.csv)

**Desktop study** · [Sensor-loss recovery and RTX 3060 benchmarks](RECOVERY.md) · [Figure](results/recovery/overview.png) · [Run instructions](experiments/README.md)

**Use the five-state C++ core for iteration. Keep the eight-state Python MPC as the reference.** The native tracker reproduces the Python reference within the tested tolerances. The experimental bicycle predictor matches individual evaluations, but replacing it in feedback changes the control trace.

[Assessment and results](ASSESSMENT.md) · [Executed notebook](Explore.ipynb) · [Raw study](results/study/runs.csv) · [Fresh seeds](results/replication/runs.csv)

## Laptop and desktop

[ComputeLab handoff](DESKTOP.md) covers the private Git remote, WSL build, CUDA check and result downloads. Run `./desktop status` on the Mac and `./desktop sync` after committing changes.

## Start here

The project runs independently of the source folders except for the optional Python comparisons. The local folder includes a tested Mac arm64 library in `build` so the notebook works immediately. The portable archive is source-only. Run the following in this directory to rebuild. The notebook contains saved outputs for reading without a compiler.

```sh
./build.sh
export PY=/Users/pranavsuresh/Code/ctrv_control/.venv/bin/python
"$PY" tests/invariants.py
"$PY" tests/gates.py
"$PY" python/bench.py build/smoke --seeds 2
```

Open `Explore.ipynb` in a Python 3 notebook environment with NumPy, SciPy and Matplotlib. Run from this directory. Change the scenario, seed, filter and control cost near the top of each section. Restart the kernel after rebuilding the shared library.

The build requires a C++17 compiler, CMake 3.18+ and Eigen 3.4-compatible headers. The local build found Eigen in a TensorFlow include directory. Only the headers are needed. Elsewhere set `EIGEN3_INCLUDE_DIR` to the parent of `Eigen/Core` and use a Python environment with `requirements.txt`. Use `PY=python3` there. Tested on macOS arm64 with Apple Clang 17, CMake 4.1.2 and Python 3.13.5. For a separate build directory export an absolute `CTRV_BUILD` before building and running.

## Reproduce

Use fresh output directories. Each suite writes every row before aggregation. A failed simulation stops the summary and leaves its error in the CSV.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
"$PY" python/bench.py build/study --start 2000 --seeds 40 --workers 3
"$PY" python/bench.py build/replication --split --start 3000 --seeds 40 --workers 3
"$PY" tests/throughput.py
"$PY" tests/audit.py
```

`tests/audit.py` checks the shipped studies. Each study contains a source and environment manifest, run-level metrics, means by cell in `summary.csv` and paired mean differences with 95% intervals in `paired.csv`. In summaries, completion and strict success are fractions. In individual rows they are indicators. The timer covers preparation, simulation and scoring through collection of rows, excluding CSV writes and bootstrap calculations.

### Optional Python comparisons

Use the Python reference at revision `ffde3cc2ad0dfde7dbbfeea0739de0e2ac90d3c0` with its locked dependencies. The adapter only replaces a function inside the comparison process. It leaves the source untouched.

```sh
export PYTHONPATH=/Users/pranavsuresh/Code/ctrv_control
export PYTHONDONTWRITEBYTECODE=1
"$PY" tests/parity.py
"$PY" python/profile_vehicle.py
"$PY" python/compare_vehicle.py > build/bicycle.json
```

**The last comparison exits nonzero when feedback parity fails**, as it did here. It saves the measurements before exiting. Run it in isolation for timing. `python/reference.py` regenerates both checked-in route CSVs from the Python spline builder, overwriting those fixtures if invoked. Rebuild the gains whenever a route changes.

## Extension points

| Module | Responsibility |
|---|---|
| `include/ctrv/core.hpp`, `src/model.cpp` | Five-state dynamics, heading differences, Jacobians and process noise |
| `src/filter.cpp` | EKF, scaled UKF, Joseph updates, innovation diagnostics and covariance stabilization |
| `src/control.cpp` | Backward Riccati recursion, reference feedforward and actuator clipping |
| `src/simulation.cpp` | Feedback or replay, sensor handling and row-major interface |
| `python/lab.py` | NumPy interface, independent random streams, faults and masks |
| `python/bench.py` | Exact polyline distance, quality checks, threaded runs and paired statistics |
| `include/ctrv/bicycle.hpp`, `src/bicycle.cpp`, `python/bicycle.py` | Experimental eight-state RK4 propagation and 9 × 9 command moments |

A reference has one row per sample with columns `x,y,v,psi,omega,a,alpha` at 0.1 s spacing. The last control is unused. A rollout of N transitions returns N rows after the initial state. Use `lab.simulate(path, gains, draws, method="ekf", gated=1, replay=False)`. The returned dictionary includes truth, estimate, full covariance, applied and raw commands, observations, NIS, observed dimension and gate decisions. Missing measurements use NaN. Gate 0 accepts all, 1 tests the available observations jointly, and 2 trusts the compass then tests GPS. Draw columns are five body-frame standard normals, three additive sensor errors in SI units and GPS/compass flags. The optional `increments=True` is for differential tests with realized state disturbances.

The C interface is internal. Use the checked NumPy functions or the typed C++ API. Raw pointers do not carry buffer lengths.
