# LQR versus MPC under GPS failure

Heading sensing: None degrees; seeds: 20 per group.

| Scenario | Estimator | Controller | Runs | RMSE (m) | Completion | Violations (% steps) | Fallback (% steps) |
|---|---|---|---:|---:|---:|---:|---:|
| gps_loss_10s | ekf | lqr | 20 | 34.70 | 0% | 81.40 | 0.00 |
| gps_loss_10s | ekf | mpc | 20 | 36.62 | 20% | 74.41 | 0.23 |
| gps_loss_10s | ukf | lqr | 20 | 48.08 | 0% | 84.99 | 0.00 |
| gps_loss_10s | ukf | mpc | 20 | 46.75 | 25% | 79.48 | 0.72 |
| gps_loss_5s | ekf | lqr | 20 | 28.44 | 5% | 83.04 | 0.00 |
| gps_loss_5s | ekf | mpc | 20 | 22.38 | 40% | 70.91 | 1.15 |
| gps_loss_5s | ukf | lqr | 20 | 46.88 | 0% | 84.80 | 0.00 |
| gps_loss_5s | ukf | mpc | 20 | 30.30 | 45% | 72.76 | 1.22 |
| nominal | ekf | lqr | 20 | 15.98 | 20% | 76.24 | 0.00 |
| nominal | ekf | mpc | 20 | 4.06 | 90% | 53.03 | 0.25 |
| nominal | ukf | lqr | 20 | 12.63 | 20% | 76.15 | 0.00 |
| nominal | ukf | mpc | 20 | 4.08 | 90% | 52.83 | 0.19 |

Paired MPC-minus-LQR differences and seed-bootstrap 95% intervals are in paired_comparisons.json.
Completion is separate from success. Solver fallback and physical violations are reported without exclusion.
Soft predicted constraints and state-dependent Gaussian disturbances do not guarantee actual feasibility.
Controller timings include QP assembly/update/solve; template construction contributes on its first use.
Cross-platform timing and bitwise reproducibility are not promised. NIS includes rejected observations.
Checkpoint/source/dependency fingerprints enforce compatible resumes; failed runs remain in denominators.
