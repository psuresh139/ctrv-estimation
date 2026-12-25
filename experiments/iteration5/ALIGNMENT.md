# Why recovery took longer

I re-scored the 32 archived traces in `fresh4-3eeaa74` using the [round four windows](../iteration4/check4.py). The 16 pairs reuse two seeds over two outage windows and four faults. These observations explain the development cases. They do not establish reliability on unseen routes.

## Ten seconds from the first accepted fix

Each of the 100 sampled instants counted once if horizontal position error or true distance from the route exceeded 2 m. A state at array index k corresponds to cross-track sample k−1. Totals below are seconds summed across 16 runs per policy.

| Policy | Position only | Path only | Both | Total | Mean per run |
| --- | ---: | ---: | ---: | ---: | ---: |
| Baseline | 2.5 | 36.7 | 1.0 | 40.2 | 2.51 |
| Round four stack | 0.0 | 50.6 | 0.0 | 50.6 | 3.16 |

Mean horizontal position error improved from 1.91 to 0.79 m immediately before the fix, from 1.72 to 0.75 m at the fix, and from 0.76 to 0.34 m one second later. The mean ten-second position RMSE improved from 0.65 to 0.41 m. Every remaining breach came from tracking the route after early loss. The largest paired regression, early 5800 with delayed bias, increased from 0.4 to 4.5 s.

## Equal time and equal travel

| Per-run mean | Early baseline | Early stack | Late baseline | Late stack |
| --- | ---: | ---: | ---: | ---: |
| Outside tolerance in first 4 s | 2.00 s | 1.33 s | 0.16 s | 0.00 s |
| Outside tolerance in next 6 s | 2.86 s | 5.00 s | 0.00 s | 0.00 s |
| Travel in 10 s | 77.55 m | 40.26 m | 62.52 m | 53.70 m |
| Cross-track RMSE in 10 s | 2.38 m | 2.46 m | 0.37 m | 0.30 m |
| Cross-track RMSE over next 40 m | 2.81 m | 2.50 m | 0.38 m | 0.32 m |
| Travel with cross-track error above 2 m in 40 m | 26.58 m | 25.47 m | 0 m | 0 m |

Distance scores weight each segment by actual distance traveled after the fix, clipping the final segment at 40 m and sampling error at its end. Equal travel does not imply identical route coordinates at the fix. Early runs covered nearly half as much ground over ten seconds. They spent longer crossing the difficult section despite smaller average error per meter. The early delayed-bias pair at seed 5800 also shows that ten-second tracking can degrade substantially. Multiple policy changes were bundled, so these observations cannot attribute the effect to the speed cap alone.

## A causal alignment measure

`alignment.assess(path, index, x, p)` projects the current estimate onto the local polyline. Lateral error is positive left of the tangent. Course includes sideslip with a low-speed denominator floor of 0.5 m/s. Projected position SD uses the full 2×2 position covariance. The one-second prediction integrates constant speed and yaw rate and projects onto the known route again. It can exaggerate error near turn transitions. No truth, fault label, realized future control, or future observation enters these calculations.

I checked two illustrative release criteria against the saved ten-second windows. Each required five consecutive qualifying samples. I scored the first qualifying time against either type of breach from that instant through one second later. Actual trajectories were unchanged.

- Estimated lateral magnitude below 2 m qualified on all 32 runs. Five had a breach in that interval, including one early stack case.
- Estimated lateral magnitude below 1.5 m and absolute heading error below 0.10 rad qualified on 7/8 early baseline, 0/8 early stack and all 16 late runs. One late baseline case still had excessive position error. Adding a 1.5 m predicted error limit and requiring lateral magnitude plus two projected SDs below 1.5 m gave the same counts. Only diagonal covariance was saved, so the latter SD check is approximate.

A strict alignment gate can hold the slower policy indefinitely within the scored window. A permissive one can admit a poorly localized vehicle. Use alignment as one input to a time-bounded speed policy, retain physical constraints, and verify release by closed-loop replay. Four local geometry tests passed for sideslip, left/right sign, covariance projection, angle wrapping, turns and repeated vertices.
