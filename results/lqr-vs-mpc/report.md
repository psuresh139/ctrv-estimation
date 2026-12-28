# LQR versus MPC under GPS failure

Heading sensing: 5.0 degrees; seeds: 100 per group.

| Scenario | Estimator | Controller | Runs | RMSE (m) | Completion | Violations (% steps) | Fallback (% steps) |
|---|---|---|---:|---:|---:|---:|---:|
| gps_bias | ekf | lqr | 100 | 3.03 | 71% | 34.05 | 0.00 |
| gps_bias | ekf | mpc | 100 | 2.87 | 80% | 31.19 | 0.02 |
| gps_bias | ukf | lqr | 100 | 3.03 | 71% | 34.06 | 0.00 |
| gps_bias | ukf | mpc | 100 | 2.87 | 80% | 31.17 | 0.02 |
| gps_loss_10s | ekf | lqr | 100 | 7.30 | 71% | 48.02 | 0.00 |
| gps_loss_10s | ekf | mpc | 100 | 8.42 | 85% | 45.80 | 0.08 |
| gps_loss_10s | ukf | lqr | 100 | 7.34 | 71% | 48.05 | 0.00 |
| gps_loss_10s | ukf | mpc | 100 | 8.24 | 86% | 45.68 | 0.08 |
| gps_loss_5s | ekf | lqr | 100 | 1.35 | 98% | 36.22 | 0.00 |
| gps_loss_5s | ekf | mpc | 100 | 1.76 | 100% | 34.00 | 0.03 |
| gps_loss_5s | ukf | lqr | 100 | 1.36 | 98% | 36.18 | 0.00 |
| gps_loss_5s | ukf | mpc | 100 | 1.76 | 100% | 33.97 | 0.03 |
| gps_outliers | ekf | lqr | 100 | 1.51 | 97% | 35.41 | 0.00 |
| gps_outliers | ekf | mpc | 100 | 1.71 | 99% | 32.33 | 0.02 |
| gps_outliers | ukf | lqr | 100 | 1.68 | 97% | 35.39 | 0.00 |
| gps_outliers | ukf | mpc | 100 | 1.71 | 99% | 32.31 | 0.01 |
| noise_mismatch | ekf | lqr | 100 | 19.52 | 22% | 81.46 | 0.00 |
| noise_mismatch | ekf | mpc | 100 | 9.73 | 52% | 69.35 | 0.24 |
| noise_mismatch | ukf | lqr | 100 | 20.70 | 23% | 81.45 | 0.00 |
| noise_mismatch | ukf | mpc | 100 | 12.10 | 54% | 69.61 | 0.37 |
| nominal | ekf | lqr | 100 | 1.39 | 97% | 34.40 | 0.00 |
| nominal | ekf | mpc | 100 | 1.60 | 100% | 31.60 | 0.02 |
| nominal | ukf | lqr | 100 | 1.39 | 97% | 34.41 | 0.00 |
| nominal | ukf | mpc | 100 | 1.60 | 100% | 31.58 | 0.02 |

Paired MPC-minus-LQR differences and seed-bootstrap 95% intervals are in paired_comparisons.json.
Completion is separate from success. Solver fallback and physical violations are reported without exclusion.
Soft predicted constraints and state-dependent Gaussian disturbances do not guarantee actual feasibility.
Controller timings include QP assembly/update/solve; template construction contributes on its first use.
Cross-platform timing and bitwise reproducibility are not promised. NIS includes rejected observations.
Checkpoint/source/dependency fingerprints enforce compatible resumes; failed runs remain in denominators.
