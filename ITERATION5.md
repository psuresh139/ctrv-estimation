# Recovering time after GPS loss

**Keep the guarded controller as an experiment.** It finished faster in every comparison on the two untouched seeds and kept the previous outage estimates exactly. The full set still contains failures. The test does not establish that faster recovery preserves every previous pass.

![Per-case times, tracking and physical compliance across 24 matched comparisons](results/iteration5/comparison.png)

## Final validation on seeds 6000 and 6001

Both controllers passed all eight paired cases. The guarded version saved **5.15 seconds** on average, with individual savings from 0.6 to 11.0 seconds. All 800 recovery samples were within both 2 m thresholds. The previous controller spent an average of 1.36 seconds outside the tracking threshold. No physical violations occurred in either arm.

The four earlier returns accounted for the gain in distance-matched tracking. On the four later returns the next-40-metre error increased by at most 0.038 m per case. Mean position RMSE in the ten seconds after return rose by 0.007 m. The controls change leaves all estimates through GPS acceptance intact. Later estimates can change as a result of different motion.

| Mean unless noted | Round 4 | Guarded |
|---|---:|---:|
| Strict passes | 8/8 | 8/8 |
| Completed | 8/8 | 8/8 |
| Route duration | 64.29 s | 59.14 s |
| Outside either tolerance in first 10 s | 1.36 s | 0.00 s |
| Over 2 m from path in first 10 s | 1.36 s | 0.00 s |
| Over 2 m from path after first 10 s | 0.31 s | 0.00 s |
| Over 2 m from path on whole route | 3.06 s | 1.39 s |
| Tracking RMSE over first 40 m | 1.069 m | 0.794 m |
| Tracking RMSE over first 10 s | 1.066 m | 0.729 m |
| Whole-route tracking RMSE | 0.960 m | 0.865 m |
| Position RMSE during outage | 0.850 m | 0.850 m |
| Position RMSE over first 10 s | 0.491 m | 0.498 m |
| Peak speed | 14.713 m/s | 12.604 m/s |
| Peak yaw acceleration | 1.331 rad/s² | 1.331 rad/s² |
| Peak lateral acceleration | 2.859 m/s² | 2.859 m/s² |
| Peak distance from path | 4.270 m | 4.270 m |
| Total solver fallbacks | 7 | 3 |

| Round 4 → guarded | Duration (s) | Outside tolerance (s) | Next 40 m RMSE (m) | Strict passes |
|---|---:|---:|---:|---:|
| 5–15 s loss | 63.98 → 58.68 | 2.73 → 0.00 | 1.53 → 0.96 | 4 → 4 |
| 15–25 s loss | 64.60 → 59.60 | 0.00 → 0.00 | 0.60 → 0.63 | 4 → 4 |
| Clean | 65.80 → 58.05 | 2.05 → 0.00 | 1.25 → 0.89 | 2 → 2 |
| Brief slip | 64.10 → 60.30 | 0.95 → 0.00 | 0.98 → 0.82 | 2 → 2 |
| Persistent negative bias | 62.80 → 57.75 | 2.20 → 0.00 | 1.19 → 0.75 | 2 → 2 |
| Delayed positive bias | 64.45 → 60.45 | 0.25 → 0.00 | 0.86 → 0.72 | 2 → 2 |

These eight cases use two independent noise seeds on one course. Each outage window contains four cases and each wheel condition contains two. The fact that the guarded controller beat round four by 5.15 s on this group does not establish how much of the original 3.33 s it recovered. That requires the following replay.

## What happened to the original 3.33 seconds

On seeds 5800 and 5801 the guarded controller was faster in 15 of 16 cases. In the other case it took 20.5 s longer. **With that failure included, mean duration fell by just 0.21 s.** Mean time outside tolerance dropped by 2.69 s. All the initial tracking gains came on the bend. Later returns spent zero seconds outside tolerance under both controllers.

### Targeted restart probe

Both candidates hit a prolonged stop on early seed 5800, with different wheel conditions. The first candidate failed the slip case. The guarded revision passed that case but failed the delayed-bias case. At about 37 s the estimated speed was near zero and steering stayed near 0.29 rad. The planner continued requesting braking and a turn. The startup guard will only initiate a restart when estimated steering is below 0.15 rad.

A [separate replay](results/iteration5/center/runs.csv) on the failed guarded case let the vehicle center the steering while retaining the brake command. The trigger requires five consecutive samples with low estimated speed, sufficient confidence, sustained braking, limited lateral motion, available grip and a steering angle too large to restart. It is for the continuous-motion simulation only. The restart guard itself is unchanged.

| Early 5800, delayed bias | Guarded | With centering |
|---|---:|---:|
| Duration | 87.9 s | 68.3 s |
| Stopped time | 17.4 s | 2.6 s |
| Peak path error | 6.19 m | 3.87 m |
| Physical violations | 0 | 0 |
| Strict result | Fail | Pass |

The new steering logic acted for nine samples beginning at 37.3 s. The [trace check](experiments/iteration5/center5.py) found no qualifying stop in the other 39 guarded trajectories across all three groups. Replacing just this failed case with its targeted replay gives an **exploratory** mean of 64.04 s and 16/16 passes on the original group. That recovers 1.44 s of the original 3.33 s, leaving 1.89 s over baseline. This calculation reuses 15 traces. It is neither a new 16-case batch nor independent evidence for the centering change. The following tables retain the original failure.

| Mean unless noted | Baseline | Round 4 | First candidate | Guarded |
|---|---:|---:|---:|---:|
| Strict passes | 15/16 | 16/16 | 15/16 | 15/16 |
| Completed | 16/16 | 16/16 | 16/16 | 16/16 |
| Route duration | 62.15 s | 65.48 s | 64.72 s | 65.27 s |
| Outside either tolerance in first 10 s | 2.51 s | 3.16 s | 0.48 s | 0.48 s |
| Over 2 m from path in first 10 s | 2.36 s | 3.16 s | 0.48 s | 0.48 s |
| Over 2 m from path after first 10 s | 0.34 s | 1.26 s | 1.20 s | 1.30 s |
| Over 2 m from path on whole route | 6.84 s | 8.45 s | 5.71 s | 5.81 s |
| Tracking RMSE over first 40 m | 1.594 m | 1.409 m | 0.782 m | 0.782 m |
| Tracking RMSE over first 10 s | 1.374 m | 1.382 m | 0.746 m | 0.746 m |
| Whole-route tracking RMSE | 1.211 m | 1.229 m | 1.119 m | 1.119 m |
| Position RMSE during outage | 1.149 m | 0.765 m | 0.765 m | 0.765 m |
| Position RMSE over first 10 s | 0.647 m | 0.411 m | 0.427 m | 0.426 m |
| Peak speed | 14.398 m/s | 11.752 m/s | 13.419 m/s | 12.661 m/s |
| Peak yaw acceleration | 1.319 rad/s² | 1.290 rad/s² | 1.336 rad/s² | 1.290 rad/s² |
| Peak lateral acceleration | 2.924 m/s² | 2.926 m/s² | 2.926 m/s² | 2.926 m/s² |
| Peak distance from path | 5.745 m | 4.244 m | 6.336 m | 6.185 m |
| Total solver fallbacks | 9 | 5 | 8 | 8 |

| Round 4 → guarded | Duration (s) | Outside tolerance (s) | Next 40 m RMSE (m) | Strict passes |
|---|---:|---:|---:|---:|
| 5–15 s loss | 65.45 → 66.21 | 6.33 → 0.95 | 2.50 → 1.21 | 8 → 7 |
| 15–25 s loss | 65.51 → 64.33 | 0.00 → 0.00 | 0.32 → 0.36 | 8 → 8 |
| Clean | 65.28 → 63.75 | 3.10 → 0.38 | 1.37 → 0.77 | 4 → 4 |
| Brief slip | 65.42 → 64.43 | 3.08 → 0.30 | 1.37 → 0.76 | 4 → 4 |
| Persistent negative bias | 65.45 → 63.10 | 3.68 → 1.23 | 1.63 → 0.91 | 4 → 4 |
| Delayed positive bias | 65.78 → 69.80 | 2.80 → 0.00 | 1.27 → 0.70 | 4 → 3 |

## Why we changed the first candidate

The test on seeds 5900–5903 exposed six failures. The first candidate saved 3.06 s on average and cut time outside tolerance by 1.16 s. But it exceeded the 15 m/s speed limit twice on seed 5902 and the 1.5 rad/s² yaw acceleration limit four times on seed 5903. Two of those runs also exceeded the 3 m/s² lateral acceleration limit. See the [per-sample events](results/iteration5/events.csv).

On the early negative-bias run at 28.8 s, estimated speed was 13.67 m/s and true longitudinal speed was already 15.05 m/s. On the delayed-bias run at 32.9 s the new steering request was positive while the estimated steering angle and yaw rate were both negative. The previous yaw check waits for the steering angle to change sign. It never evaluated that first reversal.

The [guarded revision](experiments/iteration5/run5.py) caps the post-fix planning speed at 12.5 m/s for the rest of the route. When steering demand crosses neutral against the current rotation, it limits the demand step from estimated steering to 0.040 rad if estimated speed plus two standard deviations is at least 8 m/s and opposing yaw rate exceeds 0.04 rad/s. These changes were made together after examining the first results. The two changes cannot be credited separately.

### Rerun on the four development seeds

On these 16 cases the guarded revision finished faster than round four in 14 and spent less time outside tolerance in six, with ten ties. The gain in the 40 m score was concentrated in early returns. Late returns worsened slightly on average. The delayed-bias group also lost a small amount of distance-matched accuracy. The two tables below use the same 16 cases. Each outage group contains eight cases and each fault group contains four.

| Mean unless noted | Baseline | Round 4 | First candidate | Guarded |
|---|---:|---:|---:|---:|
| Strict passes | 13/16 | 13/16 | 10/16 | 14/16 |
| Completed | 16/16 | 16/16 | 16/16 | 16/16 |
| Route duration | 63.22 s | 66.89 s | 63.83 s | 64.03 s |
| Outside either tolerance in first 10 s | 2.09 s | 1.35 s | 0.19 s | 0.19 s |
| Over 2 m from path in first 10 s | 1.84 s | 1.35 s | 0.19 s | 0.19 s |
| Over 2 m from path after first 10 s | 1.28 s | 3.01 s | 1.15 s | 1.20 s |
| Over 2 m from path on whole route | 4.66 s | 6.01 s | 2.98 s | 3.03 s |
| Tracking RMSE over first 40 m | 1.189 m | 0.866 m | 0.633 m | 0.635 m |
| Tracking RMSE over first 10 s | 1.187 m | 0.957 m | 0.702 m | 0.707 m |
| Whole-route tracking RMSE | 1.008 m | 1.031 m | 0.876 m | 0.889 m |
| Position RMSE during outage | 1.189 m | 0.805 m | 0.805 m | 0.805 m |
| Position RMSE over first 10 s | 0.741 m | 0.516 m | 0.521 m | 0.522 m |
| Peak speed | 15.120 m/s | 13.790 m/s | 15.356 m/s | 13.768 m/s |
| Peak yaw acceleration | 1.796 rad/s² | 1.571 rad/s² | 1.782 rad/s² | 1.566 rad/s² |
| Peak lateral acceleration | 2.809 m/s² | 2.776 m/s² | 3.201 m/s² | 2.737 m/s² |
| Peak distance from path | 4.823 m | 3.722 m | 3.722 m | 3.722 m |
| Total solver fallbacks | 7 | 6 | 4 | 0 |

| Round 4 → guarded | Duration (s) | Outside tolerance (s) | Next 40 m RMSE (m) | Strict passes |
|---|---:|---:|---:|---:|
| 5–15 s loss | 65.98 → 63.95 | 2.70 → 0.38 | 1.43 → 0.93 | 6 → 6 |
| 15–25 s loss | 67.80 → 64.10 | 0.00 → 0.00 | 0.30 → 0.34 | 7 → 8 |
| Clean | 68.93 → 63.20 | 2.10 → 0.00 | 0.89 → 0.53 | 3 → 4 |
| Brief slip | 65.93 → 64.95 | 0.08 → 0.05 | 0.74 → 0.65 | 4 → 3 |
| Persistent negative bias | 66.43 → 63.20 | 2.93 → 0.58 | 1.18 → 0.69 | 2 → 4 |
| Delayed positive bias | 66.28 → 64.75 | 0.30 → 0.12 | 0.66 → 0.67 | 4 → 3 |

The two [remaining yaw excursions](results/iteration5/guard/events.csv) occurred at 33.0 s on seed 5903 during the early-return slip and delayed-bias runs. The same +0.05389 rad disturbance followed the limited request. Peak yaw accelerations were 1.566 and 1.560 rad/s². Neither used a solver fallback. The guarded version fixed all three round-four failures on these seeds but introduced these two failures on previously passing cases. Passing more cases in aggregate therefore does not establish that every previous gain is preserved.

## Decision

Keep the adaptive estimator and use the guarded recovery policy for further simulation. Leave the default controller unchanged. The guarded version improved both elapsed time and time outside tolerance on average in each group. Two yaw excursions and a corridor failure prevent claiming all previous gains survived. On the next fresh comparison, test the centering change together with a yaw check that accounts for steering uncertainty before the first reversal. Track late-return error separately and keep both failed cases and solver fallbacks in the results.

## Why the previous controller lost time

On the earlier 16 runs, the round-four estimator held position error within 2 m for all 1,600 samples in the recovery windows. All 50.6 seconds outside tolerance came from following the path after early GPS returns. On the bend, the controller covered an average of 40.3 m in ten seconds, versus 77.6 m for the baseline. On the later straight it still restricted speed for about eight seconds. The old cap could rise only as fast as the upstream limit, so a gap could persist after alignment.

The [perception change](experiments/iteration5/ALIGNMENT.md) estimates signed lateral distance from the local route and predicts the error one second ahead using estimated course, sideslip and yaw. It also projects position uncertainty across the path. The [controls change](experiments/iteration5/RELEASE.md) lets aligned or converging vehicles resume the upstream cap on gentle sections. On bends it retains a curvature budget, starts releasing within six seconds and allows the cap to rise at 2 m/s². The simulated vehicle retains its original physical limits.

The initial [steering correction](experiments/iteration5/guidance.py) acts on projected error beyond the greater of 0.35 m and 1.5 estimated lateral standard deviations. It changes by at most 0.012 rad per sample, with a target for 6.5 seconds followed by decay. It preserves the acceleration request and runs before the nonlinear steering check, yaw limiter and fallback limiter. All of these changes are confined to the experimental Python driver.

## Selecting the steering correction

The desktop ran four early cases with clean wheels or delayed bias on seeds 5800 and 5801. The earlier controller is reused in both pilot tables. Gains are maximum extra steering demand in radians. Selection required all four strict passes, a lower mean duration and better distance-matched tracking. Of the two qualifying choices, 0.040 rad had the least time outside tolerance.

| Development setting | Strict passes | Duration | Outside tolerance | Next 40 m RMSE |
|---|---:|---:|---:|---:|
| Round 4 | 4/4 | 65.50 s | 5.90 s | 2.321 m |
| Speed release alone | 4/4 | 61.80 s | 4.20 s | 2.157 m |
| Release + 0.085 | 2/4 | 74.28 s | 0.00 s | 0.875 m |
| Release + 0.060 | 3/4 | 68.40 s | 0.00 s | 0.958 m |
| **Release + 0.040** | **4/4** | **62.13 s** | **0.38 s** | **1.111 m** |

Stronger corrections looked good for ten seconds but produced later corridor failures. In the 0.085 rad clean run on seed 5800 the vehicle stopped near 37 s. Estimated steering stayed near 0.30 rad, above the 0.15 rad restart threshold. It eventually drifted 6.29 m from the route. The stop occurred well after the correction decayed. This identifies a downstream failure on the changed trajectory, without proving steering alone caused the stall. The restart guard was left intact.

## What the scores measure

The desktop ran 129 simulations including 16 pilots, 48 first-test runs, 16 replays of the original cases, 32 guarded reruns of these two groups, 16 validation runs and one targeted steering replay. The eight-state Python MPC used eight CPU workers for each batch and one for the final single-case replay. Times in the tables are simulated driving times. This experiment measures controller behavior and makes no claim about GPU speedup.

Each seed in 5900–5903 and 6000–6001 sees all four wheel conditions and two cases per outage window. Each fault appears twice per window on the first four seeds and once per window on the final two. The faults are clean, +4 m/s for 0.5 s, −0.4 m/s throughout loss and +0.4 m/s beginning four seconds into loss. Round four and round five share the independent simulated 1 Hz ground-speed reference with 0.15 m/s noise. Its phase varies from 0.1 to 0.9 s by seed. Both have the same adaptive bias estimator and physical guards. The baseline predates the adaptive estimator, extra reference, reversal screen and post-fix cap. These are correlated tests on one synthetic course. Seed, phase and outage geometry cannot be isolated with this design.

- Strict success requires at least 98% progress, endpoint distance at most 5 m, no excursion beyond 5 m and no sampled violation of speed, yaw rate, yaw acceleration, longitudinal or lateral acceleration, steering angle or steering rate.
- Outside tolerance counts each 0.1 s sample once if horizontal position error or distance from the path exceeds 2 m during the ten seconds starting at the first accepted fix. The tables count all path breaches, including simultaneous position errors. The CSV column `path_only_s` excludes simultaneous breaches. The later window extends to completion. First-40-metre RMSE weights squared errors by distance traveled and clips the last segment.
- The [offline audit](experiments/iteration5/check5.py) checks sensor draws, detector decisions, route geometry, physical limits, command bounds and the post-fix activation point. It requires exact agreement with round four for the outage readings and bias decisions, all commands before the fix, and vehicle and estimated states through the fix.

## Evidence

- [Reproduction](experiments/README.md) and the [final validation traces by case](results/iteration5/validation/runs.csv)
- [First test by case](results/iteration5/runs.csv), [initial comparison figure](results/iteration5/overview.png) and [guarded rerun](results/iteration5/guard/runs.csv)
- [Original cases with the first candidate](results/iteration5/replay/runs.csv) and [with the guarded controller](results/iteration5/prior/runs.csv)
- [Initial pilot](results/iteration5/pilot/summary.csv) and [lower steering gains](results/iteration5/gentle/summary.csv)
