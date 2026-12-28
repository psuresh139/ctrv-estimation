# Keeping the vehicle inside its limits

The benchmark scores five limits: speed 15 m/s, yaw rate 0.6 rad/s, lateral acceleration 3 m/s², steering angle 35° and steering rate 45°/s. The original setup broke at least one of them on about a third of all steps, even with no sensor faults. The default (limited) setup stays inside them on more than 99.8% of steps in five of the six scenarios, not counting steering changes caused by random disturbances.

| Scenario | Setup | Finished | Steps breaking a limit | Same, without random steering kicks | Median peak lateral (m/s²) |
| --- | --- | ---: | ---: | ---: | ---: |
| No faults | original | 97.6% | 36.2% | 34.3% | 9.5 |
| | limited | 98.7% | 6.2% | 0.16% | 2.7 |
| GPS lost for 10 s | original | 64.7% | 47.1% | 45.2% | 14.8 |
| | limited | 98.7% | 6.2% | 0.15% | 2.7 |
| GPS and compass lost for 10 s | original | 7.9% | 60.0% | 58.6% | 235 |
| | limited | 98.7% | 6.2% | 0.15% | 2.7 |
| GPS outliers | original | 97.1% | 36.5% | 34.6% | 9.6 |
| | limited | 97.5% | 6.2% | 0.17% | 2.7 |
| GPS bias | original | 67.4% | 35.9% | 33.9% | 9.5 |
| | limited | 83.9% | 6.5% | 0.16% | 2.7 |
| Disturbances doubled | original | 18.4% | 76.7% | 71.5% | 98 |
| | limited | **0.3%** | 49.7% | 17.4% | 5.9 |

EKF with compass-first gating, seeds 10000–10999, none of them used for tuning. UKF results are within 0.1 points for the limited setup.

## What was wrong

Four separate causes, and fixing any one alone was not enough.

1. **The route had no slack.** It peaked at 2.99 of the 3 m/s² lateral limit, so any disturbance broke it. `data/slalom_reserve.csv` follows the same waypoints but keeps 0.3 rad/s of yaw rate free, which takes 51 s instead of 37 s. `python/plan.py` generates it.
2. **The controller did not know the limits.** It clipped its two inputs and nothing else. `limit()` in `src/control.cpp` now slows the car before the lateral limit is reached, holds back any yaw rate that still does not fit, and never asks for more than 90% of the steering rate. Its margins grow with the filter's own uncertainty.
3. **Yaw rate was nearly unobserved.** With only GPS and a 5° compass, no filter can know the yaw rate better than about 0.15 rad/s, a quarter of the limit. The limited setup adds a wheel-speed sensor (0.1 m/s) and a gyro (0.01 rad/s), as real vehicles have.
4. **The steering-rate score counted disturbances as steering.** The simulator kicks yaw rate at random every step, and the score reads each kick as the wheels turning. Even an idealized car, exactly on the original route with perfect sensing, would pass the strict check at most about 11% of the time.

The effect of each part, with no faults (400 seeds, or 1,000 for the first and last rows):

| Setup | Finished | Steps breaking a limit, without random steering kicks |
| --- | ---: | ---: |
| Original | 97.6% | 34.3% |
| Route slack only | 98.0% | 18.8% |
| Sensors only | 100% | 17.3% |
| Route slack and limiter, no added sensors | 0% | 9.0% |
| Sensors and limiter, original route | 0% | 0.2% |
| Route slack and sensors, no limiter | 100% | 1.4% |
| All three | 98.7% | 0.16% |

## How it is scored

The original columns are unchanged: `violation_pct` and `strict` still count every step, including random kicks, and `strict` is still 0% in every setup. Two columns sit beside them. `commanded_violation_pct` and `strict_commanded` use the same limits, but measure the steering change the controller asked for. On that check the limited setup passes 69% of whole runs without faults, against 0% before. Each limit also has its own column.

## What still does not work

- **Doubled disturbances.** The limited car almost always leaves the route. One typical kick is then larger than the steering is allowed to undo in one step. Without the limiter the same car finishes about 85% of the time, by breaking the limits. In an earlier Python study, [MPC finished this case more often than LQR](python-mpc-study.md), also while breaking them.
- **The limiter costs a few runs.** About 1.3% of fault-free runs do not finish. Without the limiter, none of the 400 tested failed.
- **The added sensors are idealized.** They are unbiased and never drop out. In 150 fault-free runs, small constant errors (0.15 m/s and 0.01 rad/s) left 98% finishing. At twice the speed error and three times the yaw-rate error, only 27% finished, because the filter does not estimate sensor bias.

## Reproduce

```sh
python -B tests/limits.py
python -B python/bench.py runs/limited --start 10000 --seeds 200 --split
python -B python/bench.py runs/original --start 10000 --seeds 200 --split --baseline
```
