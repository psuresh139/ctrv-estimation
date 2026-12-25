# Steering reversal while the actuator sign is uncertain

The [round five failures](../../results/iteration5/guard/events.csv) shared one disturbance realization. In both runs the steering request had already reversed. The actuator estimate was still negative but within one estimated standard deviation of neutral. The [earlier yaw check](../iteration4/YAW.md) waits for the actuator estimate to change sign. The new screen covers part of that interval.

## Intervention

Apply `protect` only after GPS acceptance, immediately after the existing neutral-crossing limit and before Shield. Keep all downstream checks. Use the sign of the current steering request to define the new direction. Require the previous demand to point in that direction by more than one actuator standard deviation, the estimated actuator to be on the old side within one standard deviation, yaw still in the old direction by more than 1.5 standard deviations, and lateral velocity still on the old side or zero. Require estimated speed plus two standard deviations of at least 8 m/s. The lateral-velocity sign is a heuristic and can be noisy near zero.

Use the same linearized tire and actuator model as the earlier yaw check, at the stressed speed. With decay D and demand gain G, the predicted end-of-tick yaw acceleration is

    D (−a r + b δ + c v_y) + G (u − δ)

The sensitivity to current steering is D b − G. Combine the scaled SDs of yaw, steering, lateral velocity and steering demand in quadrature using coefficients −D a, D b − G, D c and G. If acceleration in the requested direction plus three of these combined SDs exceeds the limit, reduce the demand toward 90% of that limit. Never change steering by more than 0.012 rad or reverse its sign. Acceleration is unchanged.

This is an exploratory stress estimate. The calculation ignores covariance between state components, tire saturation and evolving lateral velocity. The multiplier gives no calibrated probability bound. The screen has no access to true states, incoming disturbances or route labels. It does not aim to cover every yaw hazard.

## Fixed histories

I applied the screen to every post-fix `after_guide` command using the recorded state estimate, diagonal covariance and preceding command in the 40 guarded traces from `guard5-5e02d4a`, `prior5-5e02d4a` and `validation5-5e02d4a`. Exactly three of 17,416 commands changed. The action numbers below are zero-based. The final column is the recorded result under the old action.

| Early return | Action | Old rad | Proposed rad | Recorded yaw acceleration (rad/s²) |
| --- | ---: | ---: | ---: | ---: |
| 5903 slip | 329 | 0.03155 | 0.01955 | 1.566 |
| 5903 delayed | 329 | 0.03296 | 0.02096 | 1.560 |
| 6001 slip | 292 | 0.03643 | 0.02443 | 0.718 |

The thresholds were developed with these archives available. The two failed samples barely cross the screen at 1.507 and 1.503 rad/s², making the result sensitive to model and uncertainty changes. One previously safe action also changes. A fixed history cannot reveal the new motion or later interventions. Check all three in closed loop, retain failures and compare fresh seeds separately. Five algebra tests passed for symmetry, command bounds, eligibility, uncertainty sensitivity and invalid inputs.

## After the speed experiment

The initial yaw-only test passed both 5903 runs. The delayed speed policy changed the motion leading into the reversal. At 32.9 s, the estimated steering was still opposite to the request. The previous commands were +0.0103 and +0.0107 rad, below the estimated **actuator** standard deviation of 0.0127 rad. The sign of the commanded value itself is known. The slip case also had estimated lateral velocity +0.0013 m/s with standard deviation 0.0567 m/s, making its sign a weak reason to skip the check. Both events missed the first screen.

The combined candidate uses the known previous command sign and rejects a reversal only when lateral velocity in the new direction exceeds one estimated standard deviation. The remaining speed, yaw, steering and risk checks stay in place. The original and delayed-release pilots use the earlier rule. All results for seed 5903 are development evidence. Its repeated disturbances count as one noise realization.
