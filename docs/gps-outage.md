# One GPS outage, two ways to compare filters

Both examples use a generated slalom, seed 2400, and one 10-second GPS outage at 10 Hz. A compass remains available. Position RMSE is computed against simulated truth only during the outage. Cross-track RMSE measures the true route's distance to the reference path over the rollout.

| Mode | EKF outage RMSE | UKF outage RMSE | EKF cross-track RMSE | UKF cross-track RMSE |
| --- | ---: | ---: | ---: | ---: |
| Closed-loop tracking | 10.55 m | 10.54 m | 4.39 m | 4.39 m |
| Fixed-trajectory replay | 10.78 m | 10.76 m | 0.24 m | 0.24 m |

**Closed loop** sends each filter's estimate into its own controller. The simulation makes it possible for different estimates to produce different commands and realized routes. The resulting tracking error measures the combined estimation and control loop.

![Tracking, error, and commands in the closed-loop slalom](gps-outage.png)

**Fixed replay** applies truth feedback to generate one common route and verifies exact equality of truth, commands and observations between filters. It compares estimates under the same data. The fixed trajectory's smaller cross-track error comes from truth feedback, which a real vehicle would not have. This seed shows similar outage error for both filters and is an illustration. Use the six-condition paired benchmark for a broader comparison.

![Estimation comparison on the fixed trajectory](gps-replay.png)

## Reproduce

After building the Docker image as described in the [README](../README.md):

```sh
mkdir -p demo-output
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD/demo-output:/output" ctrv-estimation
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD/demo-output:/output" ctrv-estimation \
  python -B examples/gps_outage.py /output/replay --replay
```

The standalone native build and both Docker modes have dedicated validation. The legacy Python-reference UKF mismatch remains an [open research issue](research-evidence.md).
