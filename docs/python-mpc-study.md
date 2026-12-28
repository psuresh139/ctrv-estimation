# Would MPC handle what the current controller cannot?

An earlier Python project compared the LTV-LQR controller with constrained model predictive control (MPC), which plans 2 seconds ahead under the vehicle limits. MPC helped most in the case the C++ benchmark still fails, doubled disturbances. Its code, 94 tests, results and history are on the [`archive/ctrv-control`](https://github.com/psuresh139/ctrv-estimation/tree/archive/ctrv-control) branch.

These are separate experiments. Their routes, sensors and controller settings differ from the C++ benchmark, so compare rows within a table and not with [vehicle limits](limits.md).

## LQR against MPC

Five-state car, EKF, compass available, 100 paired seeds per scenario:

| Scenario | Finished, LQR → MPC | Cross-track RMSE, LQR → MPC | Steps breaking a limit, LQR → MPC |
| --- | ---: | ---: | ---: |
| No faults | 97% → 100% | 1.39 → 1.60 m | 34% → 32% |
| GPS lost for 5 s | 98% → 100% | 1.35 → 1.76 m | 36% → 34% |
| GPS lost for 10 s | 71% → 85% | 7.30 → 8.42 m | 48% → 46% |
| GPS outliers | 97% → 99% | 1.51 → 1.71 m | 35% → 32% |
| GPS bias | 71% → 80% | 3.03 → 2.87 m | 34% → 31% |
| Disturbances doubled | **22% → 52%** | 19.52 → 9.73 m | 81% → 69% |

With doubled disturbances, MPC finished 30 points more often (95% interval 19 to 40). It did not fix the limits: no run of either controller stayed inside all of them, and tracking was usually slightly worse. UKF results are similar.

## Slowing down against tightening limits

An eight-state car adds tire forces and slower actuators. Four MPC policies ran on five fresh seeds in four conditions with both filters, 40 runs each:

| Policy | Finished | What it does |
| --- | ---: | --- |
| Speed only | 40 of 40 | Slows when the estimate is uncertain or grip is low |
| Tightening only | 38 of 40 | Plans to stricter limits when uncertain |
| Plain MPC | 37 of 40 | Neither |
| Both | 36 of 40 | Slows and tightens |

Using both cut limit violations from about 9–10% of steps to under 0.3% with no faults or a GPS outage, but tracked less accurately. Five seeds per condition is too few to rank the policies.

One earlier failure is worth avoiding. Treating actuator noise as unbounded made the car stall, because the safety margins left no allowed acceleration. Accounting for command clipping took the combined policy from 0 of 6 to 6 of 6 finished routes in development.

## What it does not show

- The eight-state car has no LQR comparison, so that study does not show MPC beating LQR.
- Many MPC steps missed the 100 ms deadline. The combined policy's 95th-percentile times were about 97–376 ms with four workers.
- Everything is simulated on one synthetic route. No real vehicle was tested.

## Run it

```sh
git switch archive/ctrv-control
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.lock.txt
.venv/bin/python -m pytest tests -q
.venv/bin/python scripts/run_simulation.py --controller mpc --scenario gps_loss_10s --save outage.png
```

[Saved results](https://github.com/psuresh139/ctrv-estimation/tree/archive/ctrv-control/results) include every run. The [equations](https://github.com/psuresh139/ctrv-estimation/blob/archive/ctrv-control/DERIVATIONS.md) cover both vehicle models.
