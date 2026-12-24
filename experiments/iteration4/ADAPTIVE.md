# Switching from robust wheel fusion to joint bias tracking

In [round three](../../results/iteration3/summary.csv) the always-on joint filter reduced position RMSE on four biased routes. On the two later clean routes with Shield, mean outage position RMSE increased from 0.383 to 0.742 m. The candidate here uses independent ground speed to decide when bias tracking is warranted. The mechanism assumes synchronized, independent errors and a common longitudinal velocity. A biased reference can produce the same discrepancy as a faulty wheel.

## Decision and update order

Instantiate one tracker per continuous GPS outage. Before activation the vehicle estimate is exactly the robust wheel correction from round two. Collect paired measurements only when a reference arrives and the wheel passes its rejection gate. Discard contrasts exceeding five nominal standard deviations in absolute value. Independent wheel and reference noise give a contrast standard deviation of 0.25 m/s.

Divide each wheel-minus-reference contrast by 0.25 and clip to ±3. For every suffix of 3 to 10 usable pairs, divide the absolute sum by the square root of its length. Activate once when the maximum reaches 3.1. This exploratory score uses overlapping windows and repeated looks. It has no claimed false-alarm probability. Evidence persists between usable pairs and freezes on activation. A constant 0.4 m/s contrast reaches the threshold at four pairs, three seconds after the first supporting sample at 1 Hz.

On the crossing tick, retain the robust wheel update and its diagnostics. Use the selected references to estimate the bias from robust posterior speed minus reference. Clip each residual to ±0.75 m/s. Shrink the average toward zero using the previous 0.30 m/s prior standard deviation and a working per-pair variance of 0.0625. Contrast scores only select the window. Neither raw wheel nor reference readings are fused again as joint measurements.

Subtract the bias estimate from current speed. Correct current position using the integrated estimated forward direction between the first selected pair and the present. Leave past states unchanged. Add the corresponding rank-one bias uncertainty to the vehicle covariance and initialize the speed-bias covariance to minus the bias variance. Start the [joint update](../iteration3/BIAS.md) on the following tick. The position correction approximates velocity error as constant over the selected window. It cannot recover heading errors, uncertain onset or controller decisions already made.

## Limits and checks

Selection and estimation share observations. The initialization treats posterior speed residuals as independent across anchor times and approximates their variance. Confidence intervals need empirical assessment. Before activation, reported bias variance is the dormant prior and contributes nothing to vehicle covariance. Report missed detections separately from active bias coverage. There is no switch back during the outage, so false activation, persistent reference error and bias cessation matter.

Check exact agreement with a paired robust baseline until the crossing, including all ticks for inactive runs. Report false and missed activations, delay from onset, position and command jumps, speed coverage, route tracking and physical violations alongside position RMSE. Separate results by reference phase. The four development tests in `test_adaptive.py` cover unchanged inactive behavior, isolated outliers, phased delayed offsets in both directions, heading-dependent position correction, covariance, persistence and bounded history. All passed locally without a vehicle rollout.
