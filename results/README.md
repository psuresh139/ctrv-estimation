# Saved results

These files were kept outside the original repository. Each folder has the run manifest, summary, paired differences with bootstrap intervals, and every run in `runs.csv.gz`. Full state traces are not included.

| Folder | Runs | Source |
| --- | ---: | --- |
| `lqr-vs-mpc` | 2,400 | Five-state car, LQR and MPC, compass available |
| `lqr-vs-mpc-no-compass` | 240 | Same, without a compass |
| `vehicle-confirmation` | 160 | Eight-state car, four MPC policies, seeds 1000–1004, code at `457d628` |
| `calibration` | 18 snapshots | Bounded command prediction against 4,096 samples each |

The manifests record source hashes, dependency versions and configurations.
