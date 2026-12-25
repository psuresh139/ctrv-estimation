# Selective speed release after an accepted position fix

## Motivation

On clean runs 5800 and 5801, the early fix arrived on a bend with local curvature 0.044–0.056 m⁻¹ and estimated course mismatch 0.24–0.29 rad. The late fix arrived with curvature below 0.001 m⁻¹ and absolute mismatch below 0.03 rad. The previous policy reduced the upstream cap on both. Its 1 m/s² release rate could match the rate of increase in the upstream cap, leaving a prolonged gap even on an aligned straight.

## Candidate

Use a new Release instance per trajectory. Before acceptance or during renewed loss the output equals the upstream cap. A newly accepted fix starts the adjustment. All inputs come from the current belief, the mapped route and prior controller state.

Use maximum absolute curvature over the next 1.5 seconds at estimated speed or 8 m, whichever is longer. On a gentle approach below 0.02 m⁻¹, allow return to the upstream cap if the vehicle is aligned or converging. Alignment requires absolute course error under 0.08 rad, current absolute lateral error plus one projected standard deviation below 1.5 m, and one-second predicted absolute error plus that deviation below 2 m. Convergence requires an inward or tangent heading and a reduction in predicted error magnitude. This second test can allow release while still far from the centerline.

Otherwise target a 1.2 m/s² geometric lateral acceleration budget. Limit the target to 4.5 m/s when curvature is at least 0.025 m⁻¹ and absolute heading error is at least 0.20 rad, or when projected position uncertainty exceeds 0.75 m. Limit it to 6 m/s if convergence is absent and the projected error with uncertainty exceeds 2 m. Start returning to the upstream cap after six seconds at the latest. Once release begins, the adjustment does not reengage until a new accepted return.

The adjustment can reduce its cap at 1.5 m/s² and raise it at 2 m/s². Any stricter upstream cap applies immediately. These are rates of change in the planning cap. Plant acceleration and tire constraints require separate checks.

## Scope check

Applying the calculation to fixed histories from fresh4-3eeaa74 with reconstructed diagonal covariance gives the following numbers of samples with a reduced cap. Each group contains two seeds and four fault variants.

| GPS outage | Previous adjustment | Candidate |
| --- | ---: | ---: |
| Early | 172–177 | 61–73 |
| Late | 76–85 | 0 |

These calculations retain the archived vehicle motion and estimator history. Full covariance, future tracking and route duration will change under feedback. Compare the candidate against the prior stack with matched seeds, sensor policy and physical guards. Report duration, time outside tolerance in the first ten seconds, the first 40 m of distance-weighted error, peak deviations and all physical violations. Evaluate guidance separately to distinguish steering effects from speed release. The thresholds are experimental, and the constant-yaw projection may be inaccurate through turn transitions.
