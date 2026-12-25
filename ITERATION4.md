# Adaptive wheel bias, GPS recovery and yaw control

**Keep the yaw limiter and adaptive bias estimator available for broader simulation. Revisit the post-fix speed cap before making it the default.** The combined candidate passed all 16 fresh cases, versus 15 for the baseline. Mean position RMSE during loss fell 33%. The controller tracked the road more closely over the first 40 m after GPS returned, but drove more slowly and spent longer outside tolerance. All changes remain opt-in.

![Reversal replay and early recovery, with matched position and tracking errors](results/iteration4/overview.png)

## Fresh desktop comparisons

Each of two new noise seeds experienced both 5–15 s and 15–25 s GPS outages and all four faults. Each of these 16 cases ran twice. Both arms use the earlier startup guard, nonlinear lateral acceleration screen and fallback steering limiter. The candidate adds the adaptive estimator, yaw limiter and alignment-based speed release. The comparison tests that package. Individual changes are evaluated separately below.

| Mean per route unless indicated | Baseline | Combined |
|---|---:|---:|
| Completed | 16/16 | 16/16 |
| Passed every criterion | 15/16 | 16/16 |
| Outage position RMSE | 1.149 m | 0.765 m |
| Tracking RMSE over first 40 m after accepted fix | 1.594 m | 1.409 m |
| Tracking RMSE in first 10 s after GPS return | 1.374 m | 1.382 m |
| Start of first qualifying two-second interval | 2.09 s | 1.66 s |
| Time outside tolerance during first 10 s after accepted fix | 2.51 s | 3.16 s |
| Whole-route tracking RMSE | 1.211 m | 1.229 m |
| Route duration | 62.15 s | 65.48 s |
| Worst absolute yaw acceleration | 1.319 rad/s² | 1.290 rad/s² |
| Worst absolute lateral acceleration | 2.924 m/s² | 2.926 m/s² |
| Solver fallbacks across 16 routes | 9 | 5 |

The earlier qualifying interval and longer total time outside tolerance are compatible. A vehicle can meet both 2 m error criteria for two seconds and then drift out again. Distance-matched tracking improved in 13 of 16 pairs, while whole-route error improved in only seven. On early seed 5801 with negative bias, maximum cross-track error fell from 5.75 to 4.08 m, avoiding the baseline's only 5 m corridor failure. Neither arm exceeded a physical limit on these new seeds.

| Condition | Outage position RMSE, baseline → combined | Next 40 m tracking RMSE, baseline → combined |
|---|---:|---:|
| Clean | 0.519 → 0.519 m | 1.551 → 1.371 m |
| +4 m/s for half a second | 0.533 → 0.532 m | 1.541 → 1.367 m |
| −0.4 m/s throughout loss | 2.621 → 1.460 m | 2.240 → 1.630 m |
| +0.4 m/s starting four seconds into loss | 0.923 → 0.547 m | 1.044 → 1.266 m |

The detector activated on eight of eight biased cases and none of eight clean or slip cases. Both arms rejected all 20 injected slip readings. The independent reference arrived 0.3 or 0.7 s after loss began, then every second. Phase was fixed per seed, so these data cannot isolate phase effects. Offsets took 1.3–7.3 s to detect. The slowest switch produced a 2.27 m position correction including the ordinary wheel update. Early onset and late onset mean two timings of the same simulated route. These small, correlated samples cannot establish a real-world pass rate.

**Next experiment.** Keep the yaw and bias changes fixed. Compare normal release against a shorter alignment hold and one that releases progressively as estimated course error falls. Score the delayed-offset subgroup separately. Require both distance-matched improvement and no increase in time outside tolerance before adopting a new release rule.

## What changed in isolation

### Yaw at a turn reversal

The same disturbance recurred in two early runs of seed 5700. The steering actuator estimate had changed sign while the chassis was still rotating in the old direction. A +0.0754 rad command disturbance then drove yaw acceleration above 1.5 rad/s² at 25.8 s. The solver fallback at 28.6 s was a separate event later in the route.

The reversal limiter estimates end-of-step yaw acceleration from tire moments, actuator lag and command uncertainty. It can reduce steering demand by up to 0.02 rad while retaining the acceleration request. It runs after the nonlinear cornering check and before fallback limiting. The underlying MPC still solves its original problem.

- With the archived delayed-bias state fixed, the recorded disturbance gave 1.558 rad/s². Keeping only the steering disturbance gave 1.570. Keeping only the acceleration disturbance gave 0.782. The revised demand with both disturbances gave **1.363 rad/s²**.
- In complete paired replays, two of four previous runs passed all criteria and four of four with the limiter passed. The peak across those revised routes was 1.363 rad/s². Mean route tracking RMSE changed from 1.065 to 1.059 m on the clean pair and from 1.081 to 1.070 m on the delayed pair. Other steering changes occurred earlier in the route. Only the fixed-state replay isolates that single action.

### Rejoining the path

The original speed governor ramps up after an accepted GPS fix. The new policies start at that same fix. They look ahead at least 8 m or 1.5 seconds of travel and reserve lateral capacity by limiting target speed to √(1.2 / peak absolute curvature). The alignment policy also targets at most 4.5 m/s until estimated position is within 1 m of the selected route vertex, course error is below 0.08 rad and preview curvature is below 0.025 per metre for ten consecutive ticks. After eight seconds it releases even if those conditions have not held. The added speed target falls at up to 1.5 m/s² and rises at up to 1 m/s². An already tighter upstream cap takes precedence.

| Four clean replays | Tracking RMSE in first 10 s (m) | Next 40 m RMSE (m) | Route time (s) | Strict passes |
|---|---:|---:|---:|---:|
| Prior release | 1.613 | 1.644 | 63.6 | 4/4 |
| Curve preview | 1.320 | 1.380 | 65.0 | 3/4 |
| Preview plus alignment | 1.460 | 1.407 | 69.1 | 4/4 |

Preview alone had the lowest tracking error, but reached 3.605 m/s² lateral acceleration on 5600. Alignment kept all four routes within limits. It also increased mean time outside the 2 m tracking or localization tolerance in the first ten seconds from 3.13 to 3.60 s. A smaller RMSE does not guarantee quicker recovery. We chose the alignment policy for the fresh comparison based on these development runs.

### Switching bias estimation on demand

While GPS is missing, the robust 10 Hz wheel update runs unchanged until repeated disagreement with an independent synthetic 1 Hz speed reference warrants estimating a bias. The detector scans the most recent 3–10 usable wheel-minus-reference contrasts and clips their influence. At activation it corrects velocity and accumulated position drift, then uses the joint filter from round three for the rest of the outage. The reference has independent 0.15 m/s noise. A common bias or unavailable reference would change these results.

- With a persistent +0.4 m/s wheel offset on seeds 5600–5603, outage position RMSE fell from 2.261 to 0.814 m. Whole-route tracking RMSE rose from 0.714 to 0.824 m. The previous always-on joint estimator was more accurate on those biased routes at 0.581 m. Waiting for evidence has a cost.
- On 5700 and 5701, the four clean and slip cases never switched and reproduced the robust trajectories exactly. The four negative and delayed offsets activated within 2–4 s of onset. Across these eight tests the adaptive estimator alone had five strict passes versus six without adaptation. The yaw limiter was disabled in this comparison.
- The largest observed activation-sample position correction on the development runs was 1.40 m, including the ordinary wheel update. This correction can change the plan abruptly. Bias uncertainty is approximate, and the switch stays on until the outage ends.

A separate noise-only check drew 20,000 ten-second sequences per condition, sharing noise across conditions and varying reference phase. It omitted vehicle dynamics and upstream rejection. The detector triggered in 2.30% of clean sequences, 2.13% with a slip burst, 44.1% with a +0.2 m/s offset, and about 98.7% with either sign of a sustained 0.4 m/s offset. For the delayed +0.4 m/s offset it triggered on or after onset in 86.0% and prematurely in 0.44%. These are detector diagnostics, not vehicle-level probabilities.

## Evidence

The laptop was used for implementation, 43 unit checks and trace audits. The desktop ran all vehicle and sensor simulations on the CPU under WSL. No GPU latency claim is implied. The archived replays share seeds and some comparators. The two fresh seeds are reused across fault conditions and onset times. These are engineering comparisons on a simulated continuous-motion course, with physical limits checked at 10 Hz.

The audit checks route geometry, acceptance and outage timing, sampled yaw acceleration from stored tire states, speed noise streams, detector decisions, cap and yaw changes, fallback commands and matched prefixes. The speed reference is separate from GPS. A strict pass requires finishing at least 98% of the route within 5 m of the endpoint without leaving the 5 m corridor or exceeding any of seven vehicle limits.

[Paired traces and scores](results/iteration4/pairs.csv) · [Grouped outcomes](results/iteration4/summary.csv) · [Yaw replay](results/iteration4/reversal.json) · [Detector test](results/iteration4/contrast.json) · [Run manifests](results/iteration4/manifests.json) · [Reproduction guide](experiments/README.md) · [Perception notes](experiments/iteration4/ADAPTIVE.md) · [Controls notes](experiments/iteration4/YAW.md)
