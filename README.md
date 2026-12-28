# CTRV estimation and control

A CPU benchmark for tracking through simulated sensor outages. The C++17 core runs constant-turn-rate dynamics, EKF and UKF state estimation, and a finite-horizon LTV-LQR controller. A checked NumPy interface generates seeded faults, runs closed-loop scenarios, and scores estimation and tracking separately.

[![Two simulated cars recovering after GPS returns, seen from matched chase cameras](docs/media/gps-recovery-chase.gif)](docs/gps-recovery.md)

*Two research controllers replay the same GPS outage. Of eight validation pairs, this one has the largest gap in time spent off the route. It comes from the eight-state Python study on the `archive/ctrv-lab` branch, not from the C++ example below. [Watch both clips and see all eight pairs](docs/gps-recovery.md).*

## GPS outage in the C++ benchmark

![Native C++ closed-loop slalom with a simulated GPS outage](docs/gps-outage.png)

The car follows a slalom through a 10-second GPS outage and stays under its lateral acceleration limit. In the original setup, the [position estimate drifted more than 20 m and lateral acceleration reached nearly five times the limit](docs/gps-outage.md). [What changed, and what still fails](docs/limits.md).

## Run the example

```sh
docker build -t ctrv-estimation .
mkdir -p demo-output
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD/demo-output:/output" ctrv-estimation
```

The example writes `gps-outage.png` and `metrics.json`. EKF and UKF use shared noise draws on a generated slalom. A compass, wheel speed and gyro remain available during the 10-second GPS outage. Add `--baseline` for the original setup without the last two. The estimates feed separate closed loops, so actual trajectories may differ. Add `--replay` to the native example command to isolate estimation on identical truth, applied commands and observations. Give the replay its own output folder.

For a native build, use CMake 3.18+, a C++17 compiler, Eigen 3.4 headers and Python 3.12. Set `EIGEN3_INCLUDE_DIR` if needed to locate the directory containing `Eigen/Core`.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
python -B tests/invariants.py
python -B tests/gates.py
python -B tests/parity.py
python -B tests/limits.py
python -B examples/gps_outage.py demo-output
python -B python/bench.py runs/smoke --seeds 2 --workers 2
```

The benchmark uses paired draws in six synthetic conditions. It writes to a new output directory. With `--split`, it compares the joint observation gate with a compass update followed by conditional GPS gating. With `--baseline`, it runs the original route and sensors without the limiter.

| Module | Responsibility |
| --- | --- |
| `src/model.cpp` | Five-state dynamics, Jacobians and process noise |
| `src/filter.cpp` | EKF, scaled UKF, heading residuals and observation gating |
| `src/control.cpp` | LTV-LQR gains, feedforward, actuator clipping and vehicle limits |
| `python/plan.py` | Slalom timing that leaves room for disturbances |
| `tests/reference.py`, `tests/parity.py` | Independent NumPy version and comparison with the C++ core |
| `src/simulation.cpp` | 10 Hz simulation, sensing, estimation and feedback |
| `python/lab.py`, `python/bench.py` | Validated NumPy interface, seeded disturbances and paired evaluation |
| `src/bicycle.cpp` | Experimental eight-state prediction and command moments |

State is x, y, speed, heading and yaw rate. Inputs are longitudinal and yaw acceleration. Use the typed C++ interface in `include/ctrv/core.hpp` or the validating Python wrapper. The C bridge is internal.

This is a simulation benchmark. The displayed trajectory pair is illustrative. The default setup stays inside the scored vehicle limits on more than 99.8% of steps in five of the six conditions, not counting steering changes caused by random disturbances. In the sixth, where disturbances are twice as strong, it loses the route. See [vehicle limits](docs/limits.md) for the measurements, [an earlier Python study](docs/python-mpc-study.md) where MPC coped better with that case, and [research evidence](docs/research-evidence.md) for archived results.
