# Perception audit and candidate correction

## Prior evidence

In the [original paired runs](../../results/recovery/runs.csv), adding synthetic longitudinal speed to recovery reduced outage position RMSE in all six comparisons. Mean error fell from 3.028 to 0.487 m. The fraction of steps exceeding physical limits increased in three of six comparisons. The worst such increase was from 3.25% to 6.18% on early seed 5401. The two onsets share three seeds. They provide limited evidence about rare failures.

The simulator applies a scalar longitudinal-speed correction only when GPS is absent. Its 0.20 m/s noise is independent and unbiased. It measures body velocity directly, bypassing wheel slip, wheel radius uncertainty, lag and quantization. The prior correction trusts every speed reading and contracts covariance even when the reading is implausible. The recorded GPS/compass innovation and gate counters exclude this separate speed correction.

The existing joint GPS/heading gate can discard usable heading when GPS returns. The first returning GPS fix was accepted in all prior routes, so that potential failure does not explain the observed stall. The first physical violations also preceded wheel activation. Keep the speed intervention separate from controller changes when attributing improvements.

## Candidate

`perception.fuse(x, p, reading)` takes the post-heading state and covariance and one longitudinal speed sample. It has no access to truth, fault labels or future values. Compute the absolute innovation in units of predicted standard deviation, using S = P[2,2] + 0.04. Readings through 3 standard deviations use the original update. Between 3 and 5, a raised cosine reduces the gain smoothly from full to zero. At 5 or above, or for missing or nonfinite readings, retain the input belief. These are fixed development thresholds.

For a nonzero weight w, the effective measurement variance is 0.04 + (1/w − 1)S. The implementation evaluates the Joseph covariance correction using the equivalent scaled noise term to avoid division near w = 0. Because the weight depends on the data, that covariance is a model approximation and needs empirical consistency checks.

Log `nis`, `innovation_mps`, `weight`, `downweighted` and `rejected` for the actual wheel correction. Missing readings have null innovation diagnostics. Do not count disabled updates as rejections. Test paired clean inputs, a fixed slip burst and a persistent small bias with identical plant and sensor draws. A constant bias may be absorbed into velocity, producing small innovations despite accumulated position error. A bad prior can also reject correct measurements. This stateless correction cannot distinguish those cases. Keep outage error, GPS reacquisition, completion and actual physical violations visible separately.

## Unit checks

Run `python experiments/iteration2/test_perception.py` from the lab directory with NumPy and SciPy available. Five tests passed on the development Mac. They cover agreement with an independent covariance formula, heading wrapping, missing or extreme readings, sensor uncertainty, input preservation, threshold continuity and malformed inputs. Simulation results are recorded separately.
