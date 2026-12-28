# Uncertainty and synthetic vehicle ablations

Policies share vehicle parameters, sensor draws, command disturbances and friction schedule. Historical CTRV results remain a separate baseline.

| Scenario | Estimator | Policy | RMSE (m) | Completion | Violations (% steps) | Fallback (% steps) |
|---|---|---|---:|---:|---:|---:|
| friction_patch | ekf | mpc | 5.33 | 80% | 21.46 | 0.30 |
| friction_patch | ekf | speed | 0.39 | 100% | 6.04 | 4.81 |
| friction_patch | ekf | tightening | 10.26 | 60% | 27.78 | 6.72 |
| friction_patch | ekf | uncertainty | 6.35 | 80% | 14.44 | 13.52 |
| friction_patch | ukf | mpc | 5.40 | 80% | 26.45 | 2.15 |
| friction_patch | ukf | speed | 1.42 | 100% | 11.71 | 4.20 |
| friction_patch | ukf | tightening | 3.38 | 100% | 12.78 | 2.24 |
| friction_patch | ukf | uncertainty | 1.18 | 100% | 2.14 | 0.23 |
| gps_loss_10s | ekf | mpc | 0.84 | 100% | 10.45 | 0.63 |
| gps_loss_10s | ekf | speed | 0.76 | 100% | 9.30 | 3.80 |
| gps_loss_10s | ekf | tightening | 1.81 | 100% | 0.91 | 0.16 |
| gps_loss_10s | ekf | uncertainty | 1.19 | 100% | 0.28 | 0.00 |
| gps_loss_10s | ukf | mpc | 0.85 | 100% | 9.98 | 0.13 |
| gps_loss_10s | ukf | speed | 0.73 | 100% | 9.00 | 4.29 |
| gps_loss_10s | ukf | tightening | 1.78 | 100% | 0.82 | 0.20 |
| gps_loss_10s | ukf | uncertainty | 1.22 | 80% | 0.23 | 0.72 |
| nominal | ekf | mpc | 0.35 | 100% | 8.77 | 0.08 |
| nominal | ekf | speed | 0.33 | 100% | 6.80 | 4.01 |
| nominal | ekf | tightening | 1.53 | 100% | 0.31 | 0.15 |
| nominal | ekf | uncertainty | 1.07 | 100% | 0.28 | 0.03 |
| nominal | ukf | mpc | 0.37 | 100% | 9.37 | 0.04 |
| nominal | ukf | speed | 0.32 | 100% | 7.44 | 3.87 |
| nominal | ukf | tightening | 1.50 | 100% | 0.39 | 0.00 |
| nominal | ukf | uncertainty | 1.22 | 80% | 0.20 | 0.49 |
| wet | ekf | mpc | 0.65 | 100% | 9.05 | 0.42 |
| wet | ekf | speed | 0.38 | 100% | 5.96 | 4.05 |
| wet | ekf | tightening | 1.88 | 100% | 5.32 | 2.42 |
| wet | ekf | uncertainty | 1.00 | 100% | 0.42 | 1.46 |
| wet | ukf | mpc | 1.08 | 80% | 9.19 | 0.78 |
| wet | ukf | speed | 0.43 | 100% | 7.64 | 4.30 |
| wet | ukf | tightening | 2.07 | 100% | 7.37 | 2.98 |
| wet | ukf | uncertainty | 1.23 | 80% | 0.53 | 0.90 |

Paired seed-bootstrap 95% intervals are in paired_comparisons.json. Completion-time comparisons include only pairs where both completed; valid-pair counts are explicit.
Per-component physical violations, slack, covariance consistency and timing remain visible. Confidence margins are uncalibrated local Gaussian surrogates; softened constraints do not establish chance feasibility.
Friction is declared available equally to all policies. A low-friction patch occurs at 15–25 seconds. Fixed normal loads, synthetic tire parameters and low-speed slip regularization limit physical fidelity.
The shared time budget is twice the historical reference duration; completion time exposes the cost of slowing. Timing is descriptive for this machine.
