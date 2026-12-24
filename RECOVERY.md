# GPS recovery and physical constraints on the desktop

**Start the next study with two policies.** Recovery with a speed measurement gave the best mean tracking result, 0.359 m. Recovery with constraint tightening and no added sensor gave 0.870 m with far fewer physical violations, 0.209% of steps versus 6.987%. Both finished six of six trials. The version with all three features stalled once. Keep the original Python bicycle controller as the numerical reference.

![Matched synthetic trials and initial RTX timings](results/recovery/overview.png)

## What changed

The controller still tracks an eight-state dynamic bicycle with lagged acceleration and steering, saturated tire forces and bounded actuator commands. It solves a 20-step quadratic program every 0.1 s. Speed, yaw, acceleration, steering, steering rate and track envelopes are soft predictions. The audit measures realized violations directly. Command clipping alone cannot ensure physical compliance.

- **Recovery** starts when a GPS sample is missing. A second speed cap follows the largest horizontal position covariance eigenvalue λ, using the target max(2, 6/√(1+λ/9)) m/s. The governor also uses estimated speed, the prior limit and the existing uncertainty cap. After an accepted fix it allows a one-time backward search of 20 reference vertices, replans from the estimated position and releases the extra cap by 0.1 m/s per step. It never reads the future outage schedule.
- **Speed sensing** adds an independent longitudinal velocity observation during the outage only, with simulated standard deviation 0.20 m/s. A scalar Kalman correction follows the UKF update. This is an idealized extra sensor. Real wheel slip, scale error and bias remain untested.
- **Tightening** uses the existing uncertainty margins and 512 projected samples for acceleration quantiles. It protects physical envelopes at the cost of slower progress and larger tracking errors in these trials.

## Matched results

All entries are arithmetic means of six runs, except completion counts. Each policy saw the same three seeds, 5400–5402, twice on one COTA-inspired route. GPS disappeared for 10 seconds at t = 5 or 15 s. Heading remained available. Friction was 0.9. The 36 primary runs were followed by 18 exploratory runs on the same seeds, marked †. These are development comparisons with only three independent noise seeds. No unseen-route or safety conclusion follows.

| Policy | Finished | Outage position RMSE, m | Route cross-track RMSE, m | Steps over physical limits | Distance over limits | Mean duration, s |
|---|---:|---:|---:|---:|---:|---:|
| Base MPC | 6/6 | 4.235 | 0.685 | 13.393% | 18.164% | 47.4 |
| Speed cap | 6/6 | 4.491 | 0.836 | 12.441% | 16.602% | 50.2 |
| Recovery | 6/6 | 3.028 | 0.455 | 7.062% | 9.125% | 55.9 |
| Speed cap + sensor | 6/6 | 0.557 | 0.443 | 9.153% | 12.045% | 49.6 |
| Recovery + sensor | 6/6 | 0.487 | 0.359 | 6.987% | 9.102% | 53.6 |
| Speed cap + tightening | 6/6 | 2.107 | 1.358 | 0.256% | 0.355% | 58.3 |
| Recovery + tightening † | 6/6 | 1.956 | 0.870 | 0.209% | 0.340% | 64.1 |
| Speed cap + tightening + sensor † | 6/6 | 0.494 | 1.332 | 0.204% | 0.303% | 57.8 |
| Recovery + tightening + sensor † | 5/6 | 0.473 | 1.047 | 0.216% | 0.342% | 65.9 |

Recovery improved cross-track RMSE and step violation rate against the speed cap in all six matched comparisons. It slowed average outage speed from 8.21 to 4.95 m/s and added 5.7 s to mean route time. Adding the simulated speed reading to recovery reduced mean outage position error from 3.028 to 0.487 m, an 84% reduction. Adding tightening to recovery reduced physical violations in all six comparisons but increased tracking error in all six.

**Failure cases matter.** All 54 accepted the first returning GPS sample and attained at least 20 consecutive samples within 2 m for both position estimation and track error. This measures initial recovery, not continued progress. Early outage, seed 5401, with all three features reached 89.27% progress by the 92.8 s timeout. Its reference index stayed at 383 from 53.4 s onward. It moved only 0.44 m net in the last 20 s and finished 40.14 m from the endpoint with zero solver fallbacks. The recorded terminal demand was braking despite a 5.42 m/s cap. The cause of the stall is unresolved.

No run passed strict success. The first physical violation occurred at 0.1 or 0.3 s, before any outage. This merits a separate startup study with the same initial estimate offset, actuator state and command disturbances. Keep the original all-step score. Both tightened sensor variants recorded zero violations during the outage itself. A low violation fraction can conceal prolonged stationary time, so distance exposure and route duration are reported alongside it.

The Mac audit checked every saved trace against the complete reference polyline, command bounds, outage masks, endpoint criteria and recorded component flags. Physical exposure excludes the separately reported 5 m corridor. Completion requires at least 98% projected progress and endpoint error ≤5 m. The control runs used six desktop processes. Their latency figures include contention and do not demonstrate real-time operation.

[Individual runs](results/recovery/runs.csv) · [By onset](results/recovery/summary.csv) · [Matched differences](results/recovery/paired.csv) · [Manifest](results/recovery/manifest.json)

## Where the RTX 3060 helped

The Mac was used for development, auditing and plotting. All simulations and timing were on the Ryzen 7 5700G desktop with a 12 GB RTX 3060 under WSL. The new double-precision CUDA kernel computes the means and covariances of bounded command disturbances. Each reference stage needs 81 perturbed plus one nominal RK4 trajectory. The UKF, QP solve and path planning stay on the CPU.

The first low-friction test found a 3.49 × 10⁻¹⁰ shift error at saturation. Factoring the residual tire-force budget as (B − |F|)(B + |F|) ensures zero residual grip at equality. The corrected code passed the unchanged 10⁻¹⁰ absolute plus 10⁻⁹ relative tolerance on 2,560 recorded stages and 384 stress inputs. Maximum absolute CUDA mean error was 1.19 × 10⁻¹⁴. The recorded stages were reconstructed from the saved path indices and speed caps.

**Wall time in milliseconds, median / p95.** Twenty warmed repetitions per backend, rotating order. Includes output allocation, device transfers, synchronization and host diffusion. Rows use the CPU thread count with the best median among 1, 4, 8 and 16, with one worker for one stage. Initial GPU setup plus one horizon took 444 ms. Some WSL device-event durations exceeded host wall times, so use the host measurements below.

| Work | CPU threads | CPU | CUDA |
|---|---:|---:|---:|
| One estimator stage | 1 | 0.30 / 0.40 | 0.66 / 0.86 |
| One 20-stage MPC horizon | 8 | 1.92 / 2.21 | 0.96 / 1.29 |
| 8 horizons | 16 | 5.86 / 6.83 | 3.20 / 10.11 |
| 32 horizons | 16 | 21.97 / 26.25 | 63.57 / 76.79 |
| 128 horizons | 16 | 79.99 / 96.99 | 85.27 / 230.38 |

**Keep single-stage prediction on CPU.** One MPC horizon is the best initial GPU target. The 8-horizon median improved while its p95 worsened. Large workloads varied substantially across sessions. A separate 20-repeat trial gave 10.39 ms for 32 horizons and 38.90 ms for 128 with full transfers, versus CPU medians of 20.51 and 79.64 ms. Splitting into 80- or 160-stage calls was slower than a single call in that repeat. The source of the variability is unknown. Report both measurements until replicated under controlled desktop load.

### Feedback acceptance

In four paired six-second nominal trials, replacing only the MPC horizon moments reduced mean controller p95 from 84.03 to 62.95 ms versus Python. Mean simulation wall time fell from 6.12 to 4.89 s. **All four failed numerical equivalence**, despite matching gates and solver fallback decisions. The largest command difference was 0.02865 in native command units. These short runs do not establish performance during GPS loss.

On seed 702, two controllers receiving identical state histories disagreed on six commands. Despite covariance differences below 1.8 × 10⁻¹⁵, an eigenvector flipped sign at the worst sample. A finite set of projected Sobol samples changes with this sign. The acceleration quantile difference reached 0.1033 m/s². Using a symmetric covariance square root reduced the same-input discrepancy to 6.7 × 10⁻¹⁵. It also changed some reference bounds by up to 0.303 m/s², so it requires fresh calibration. With that alternative on both backends, three of four feedback comparisons passed. Seed 702 still failed with a maximum command difference of 0.000298. Both tests used 10⁻⁵ absolute plus 10⁻⁵ relative tolerance.

**Next decision.** Keep CUDA available for fixed-input experiments. Before enabling it in feedback, isolate the remaining seed 702 discrepancy with identical QP matrices and solver warm starts, and recheck coverage for the revised sampler. For control, address the startup violations and the low-speed stall before testing new seeds, biased speed measurements and low-friction turns.

[Reproduce](experiments/README.md) · [GPU measurements](results/rtx3060/gpu.json) · [Repeat timings](results/rtx3060/chunks.json) · [Feedback](results/rtx3060/feedback.json) · [Sensitivity](results/rtx3060/sensitivity.json) · [Revised feedback](results/rtx3060/symmetric_feedback.json)
