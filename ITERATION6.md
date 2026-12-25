# Driving time and yaw after GPS recovery

**Both known yaw violations cleared.** On early seed 5903 the peak absolute yaw acceleration fell from 1.566 to 1.490 rad/s² during slip and from 1.560 to 1.447 rad/s² with delayed bias. Both are below 1.5 rad/s². The first has only 0.010 rad/s² of margin. A previously safe comparison on seed 6001 stayed below the limit.

**The original time penalty was recovered in a composite replay.** On the 16 historical cases, mean driving time progressed from 62.15 s before the penalty to 65.48 s in round four, 64.04 s with round-five centering and 62.27 s in a full rerun with revised speed and yaw control. A subsequent change on bends brought the estimated mean to **61.88 s** using four reruns and twelve unchanged histories. All 16 passed. The 40 m recovery RMSE and time outside tolerance stayed exactly the same as with centering. Whole-route RMSE increased slightly from 1.062 to 1.067 m.

![Route time, historical yaw peaks and per-case outcomes on the first four new seeds](results/iteration6/overview.png)

The first fresh batch had two existing lateral acceleration failures. A later validation found two new yaw failures, both fixed in targeted replays. The [final independent check](results/iteration6/confirmation/summary.csv) passed 4/4. No changes to the default controller were made.

## First fresh comparison

All 32 runs on seeds 6100–6103 completed. The revised policy saved 0.55 s on average. Nine cases were faster, four tied and three were slower. The median saving was 0.25 s. All 16 pairs matched on outage position RMSE, first-40-metre tracking RMSE and time outside tolerance. Whole-route RMSE fell 0.010 m on average. One early delayed-bias case on seed 6101 worsened by 0.243 m.

**Both controllers passed 14 of 16.** In the two late cases on seed 6102, the same [lateral acceleration event](results/iteration6/fresh/events.csv) reached −3.014 m/s² at 11.2 s, exceeding the 3 m/s² limit before GPS loss at 15 s. Neither controller had a yaw violation. Comparing command histories confirmed this event preceded the changes. These two failures remain in the results.

| Mean unless indicated | Previous | Revised |
|---|---:|---:|
| Strict passes | 14 | 14 |
| Route duration | 64.40 s | 63.85 s |
| Outside tolerance in first 10 s | 0.375 s | 0.375 s |
| Tracking RMSE over first 40 m | 0.802 m | 0.802 m |
| Tracking RMSE over first 10 s | 0.797 m | 0.797 m |
| Whole-route tracking RMSE | 1.054 m | 1.044 m |
| Over 2 m from path, whole route | 5.24 s | 5.08 s |
| Position RMSE during loss | 0.694 m | 0.694 m |
| Time at zero longitudinal speed | 0.32 s | 0.24 s |
| Below 3 m/s after recovery window | 5.41 s | 4.90 s |
| Peak speed | 13.810 m/s | 14.325 m/s |
| Peak yaw acceleration | 1.457 rad/s² | 1.457 rad/s² |
| Peak lateral acceleration | 3.014 m/s² | 3.014 m/s² |
| Peak distance from route | 4.259 m | 4.259 m |
| Total solver fallbacks | 6 | 4 |

| Previous → revised | Route time (s) | Outside tolerance (s) | First 40 m RMSE (m) | Strict passes |
|---|---:|---:|---:|---:|
| Early outage | 63.688 → 63.038 | 0.750 → 0.750 | 1.210 → 1.210 | 8 → 8 |
| Late outage | 65.112 → 64.663 | 0.000 → 0.000 | 0.394 → 0.394 | 6 → 6 |
| Clean wheels | 63.900 → 63.525 | 0.000 → 0.000 | 0.658 → 0.658 | 4 → 4 |
| Brief slip | 64.900 → 63.800 | 0.800 → 0.800 | 0.916 → 0.916 | 3 → 3 |
| Persistent negative bias | 64.225 → 63.750 | 0.000 → 0.000 | 0.741 → 0.741 | 4 → 4 |
| Delayed positive bias | 64.575 → 64.325 | 0.700 → 0.700 | 0.894 → 0.894 | 3 → 3 |

## Original cases and the bend replay

The full rerun retained the earlier restart correction for every case. Twelve routes improved, three tied and one took longer. The tables here show that full rerun before the separate bend adjustment.

| Mean unless indicated | Previous | Revised |
|---|---:|---:|
| Strict passes | 16 | 16 |
| Route duration | 64.04 s | 62.27 s |
| Outside tolerance in first 10 s | 0.475 s | 0.475 s |
| Tracking RMSE over first 40 m | 0.782 m | 0.782 m |
| Tracking RMSE over first 10 s | 0.746 m | 0.746 m |
| Whole-route tracking RMSE | 1.062 m | 1.081 m |
| Over 2 m from path, whole route | 5.02 s | 5.11 s |
| Position RMSE during loss | 0.765 m | 0.765 m |
| Time at zero longitudinal speed | 0.65 s | 0.22 s |
| Below 3 m/s after recovery window | 7.98 s | 5.84 s |
| Peak speed | 12.661 m/s | 12.661 m/s |
| Peak yaw acceleration | 1.290 rad/s² | 1.290 rad/s² |
| Peak lateral acceleration | 2.926 m/s² | 2.926 m/s² |
| Peak distance from route | 4.244 m | 4.244 m |
| Total solver fallbacks | 7 | 5 |

| Previous → revised | Route time (s) | Outside tolerance (s) | First 40 m RMSE (m) | Strict passes |
|---|---:|---:|---:|---:|
| Early outage | 63.763 → 60.788 | 0.950 → 0.950 | 1.207 → 1.207 | 8 → 8 |
| Late outage | 64.325 → 63.750 | 0.000 → 0.000 | 0.358 → 0.358 | 8 → 8 |
| Clean wheels | 63.750 → 61.500 | 0.375 → 0.375 | 0.771 → 0.771 | 4 → 4 |
| Brief slip | 64.425 → 61.700 | 0.300 → 0.300 | 0.758 → 0.758 | 4 → 4 |
| Persistent negative bias | 63.100 → 64.050 | 1.225 → 1.225 | 0.907 → 0.907 | 4 → 4 |
| Delayed positive bias | 64.900 → 61.825 | 0.000 → 0.000 | 0.695 → 0.695 | 4 → 4 |

The one slower route was early negative bias on seed 5800. It took 69.4 s, up from 61.0 s. Near 36 s, the estimated speed plus two standard deviations was already below the lowest speed in the next 12 m. The controller was still braking for a falling speed profile. The [bend adjustment](experiments/iteration6/slowdown.py) temporarily flattens that profile when the actuator is already braking and the speed deficit is clear. The MPC still selects the brake command. The intervention applies only after the same recovery gates as the other speed changes.

The [scope check](experiments/iteration6/composite6.py) reconstructed the first activation from every frozen trajectory. Four original cases and two first-test cases qualified. All six were rerun on the desktop with an exact match up to the trigger. The slow case improved to 63.4 s, still 2.4 s slower than the prior centered run. The other three original cases saved 0.1 s each. Mean time more than 2 m off the path over the whole route fell from 5.02 to 4.76 s compared with centering. The two reruns on the first fresh group left its mean time and strict passes unchanged.

The [original composite](results/iteration6/bends/composite.csv) and [first fresh composite](results/iteration6/additional/composite.csv) label reused rows and reruns. For a deterministic controller with identical inputs through the first change, a rule that never activates cannot alter the trajectory. These are diagnostic estimates using the earlier runs. The final validation below runs both controllers from scratch.

## Independent bend validation and braking follow-up

The bend version then ran on eight new cases across seeds 6200 and 6201. Both arms kept first-40-metre tracking at 0.546 m RMSE and recorded zero seconds outside tolerance after acceptance. Duration fell from 63.75 to 62.78 s and whole-route tracking RMSE from 0.908 to 0.901 m. Total time beyond 2 m on the whole route rose from 2.71 to 2.95 s. **Strict passes fell from 8/8 to 6/8.**

On late clean and negative-bias cases with seed 6201, the [new yaw failures](results/iteration6/validation/events.csv) occurred at 55.5 s. Both saw the same +0.06497 rad disturbance during a large steering reversal under braking. Estimated yaw rates were around −0.038 rad/s, just inside the previous crossing check's 0.04 rad/s threshold. The bend adjustment was inactive in both trajectories. The earlier reversal rule required the previous command to have changed sign already.

The subsequent [braking check](experiments/iteration6/yaw6.py) handles the first reversal under braking. It requires at least 1 m/s² estimated braking, a steering step above 0.06 rad, opposing estimated yaw of more than one standard deviation and a speed estimate plus two standard deviations of at least 8 m/s. It limits the steering step to 0.04 rad without changing the brake demand. An [offline check of 43 histories](results/iteration6/braking_scope.csv) found only the two 6201 triggers. The correction is a development result. The reported 6/8 validation score stays as measured.

In [targeted replays](results/iteration6/braking/runs.csv) both cases passed. The first changed command was at 55.4 s in each trajectory. Peak absolute yaw acceleration decreased from 1.591 to 1.291 rad/s² and from 1.528 to 1.267 rad/s². Both durations and recovery scores were unchanged.

## Final independent check

Four additional untouched seeds 6300–6303 ran one matched pair each, with early clean, late slip, early negative bias and late delayed bias respectively. Both controllers passed all four. The final candidate took 62.825 s versus 63.725 s on average. The 0.90 s gain was concentrated in the slip case, which improved by 3.6 s. The other changes were +0.2, −0.2 and 0.0 s. First-40-metre tracking RMSE stayed at 0.634 m and neither controller left tolerance during recovery. Whole-route RMSE improved from 0.956 to 0.922 m. Peak yaw acceleration was 1.289 rad/s² with the final policy.

The [four confirmation pairs](results/iteration6/confirmation/runs.csv) exercise the complete controller but none activated the new braking check. The targeted replays remain the only direct evidence that this particular check corrects the failures. The sample is too small to establish a general pass rate.

**Recommendation** — Keep the final policy available as an experiment. The two historical yaw events and both subsequent braking events passed their replays. The pre-outage lateral acceleration event on seed 6102 remains open. The next benchmark should test simultaneous braking and steering changes across independent disturbances and investigate that earlier event before promoting the policy.

## What changed

The [perception review](experiments/iteration6/YAW.md) found that the steering demand had reversed before the estimated wheels crossed neutral. The estimated angle was still negative but within one standard deviation of zero. The prior controller waited for a sign change. The new check projects yaw acceleration under uncertainty and can reduce steering by up to 0.012 rad. It runs after the earlier neutral-crossing check and before the nonlinear, yaw and fallback limits. It does not change the acceleration request.

The [controls review](experiments/iteration6/PACE.md) localized about 1.24 s of the outstanding 1.89 s to later sections of the course. When the nominal road speed drops, the reference can ask for deceleration even if the vehicle is already slower than the upcoming minimum. The new policy flattens that reference selectively. On clear straights it also adjusts the planning ceiling using speed uncertainty and the acceleration still in the actuator. On slow, aligned straights it can increase a positive acceleration request. Braking, coasting and restart requests remain unchanged by that adjustment.

The final controller delays the speed changes until both ten seconds have elapsed since the first accepted fix and the estimated path index has advanced at least 45 m. The yaw check can act earlier. Scoring uses actual distance traveled, so this timing rule alone does not guarantee unchanged tracking.

### What the pilots ruled out

- In the [steering-only pilot](results/iteration6/pilot/yaw.csv) the two 5903 peaks fell to 1.433 and 1.447 rad/s². A previously safe comparison on seed 6001 also passed. The [acceleration-only pilot](results/iteration6/pilot/drive.csv) saved 0.54 s on average across five other cases.
- [Changing speed immediately](results/iteration6/pace/runs.csv) passed all eight pilot routes but increased time outside tolerance from 1.5 to 2.3 s on the early clean 5801 run. Its next-40-metre tracking RMSE rose from 1.329 to 1.617 m.
- [Delaying the speed change](results/iteration6/held/runs.csv) preserved those early tracking scores but brought back both yaw violations. Small changes in speed changed the sequence of steering demands. The first check treated a small known command as uncertain and a tiny estimated lateral velocity as conclusive. The final check uses the actual sign of the previous command and accounts for uncertainty in sideways motion. See the [recorded failures](results/iteration6/held/events.csv).

## Evaluation

The desktop ran 107 simulations on the eight-state CPU reference. These include 24 pilot runs, 19 historical reruns, 32 runs in the first fresh comparison, six bend reruns, 16 validation runs, two targeted braking reruns and eight final confirmation runs. The 16 original comparisons use the archived guarded controller with the centered restart replay substituted for early 5800 delayed bias. That was the only guarded case that triggered centering in the earlier audit. The other three historical cases cover the steering incidents and a previously safe return. All historical cases are development evidence. For fresh runs, centering was enabled in both arms and all trajectories were simulated anew.

Four new noise seeds (6100–6103) each received all four wheel conditions. Two cases per seed had loss from 5–15 s and two from 15–25 s. Each condition occurred twice in each window. The wheel conditions are clean, +4 m/s for half a second, persistent −0.4 m/s and +0.4 m/s starting four seconds into loss. The independent 1 Hz speed observation had a phase of 0, 0.3, 0.5 or 0.8 s by seed. The controllers share a synthetic course, so the 16 cases represent four independent noise draws. The timings are simulated driving times and do not measure GPU performance.

The [audit](experiments/iteration6/check6.py) rechecks the route geometry, command bounds and all seven physical limits at 10 Hz. Strict success requires at least 98% course progress, finishing within 5 m of the endpoint, remaining within 5 m of the path and passing all physical limits. Outside tolerance counts time in the first ten seconds from the accepted fix when horizontal position error or path distance exceeds 2 m. The next-40-metre score weights squared path errors by actual travel. Means weight each route equally, including failed routes. The checks require identical sensor readings and bias decisions during loss and identical state histories up to the first changed command.

[Reproduction instructions](experiments/README.md) · [Fresh pairs](results/iteration6/fresh/runs.csv) · [Fresh summaries](results/iteration6/fresh/summary.csv) · [Historical pairs](results/iteration6/regression/runs.csv) · [Original 16](results/iteration6/regression/original.csv) · [Reversal checks](results/iteration6/regression/incidents.csv)
