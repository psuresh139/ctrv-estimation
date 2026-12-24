# Wheel bias, slip and lateral acceleration

**Keep rejecting large wheel slips. Test the nonlinear steering screen with fallback limiting, and keep bias estimation optional.** The screen cleared the original 3 m/s² violation. A new failure occurred on solver fallback. A replay with fallback limiting removed that lateral exceedance, but a yaw-acceleration violation remained. The most effective bias correction needed an independent speed measurement and hurt localization when the wheel was unbiased.

The desktop completed **74 full-route simulations** across three batches. All finished, and 50 met the strict criteria. Those totals include deliberate diagnostic interventions and repeated cases. They do not estimate a deployment success rate. The Mac audit verified all 74 traces and 16 archived comparators. The original Python MPC and previous studies are unchanged. The new hooks are opt-in. CUDA was excluded from these control comparisons because the prior study found different feedback behavior.

![Bias estimation, the archived corner and matched slip diagnostics](results/iteration3/overview.png)

## Results on the two new seeds

Early seed 5700 lost GPS from 5 to 15 s. Late seed 5701 lost it from 15 to 25 s. Each row below is a mean of two routes with the same steering screen and common noise streams. The joint column adds a simulated ground-speed reading and a bias state. The individual contributions are separated in the four positive-bias replays below.

| Wheel condition | Position RMSE during loss, wheel → joint (m) | Whole-route cross-track RMSE, wheel → joint (m) | Strict passes, wheel → joint |
|---|---:|---:|---:|
| Clean | 0.383 → 0.742 | 1.142 → 1.065 | 1/2 → 1/2 |
| +4 m/s for 0.5 s | 0.361 → 0.739 | 1.002 → 1.072 | 2/2 → 1/2 |
| −0.4 m/s for 10 s | 1.920 → 0.588 | 1.267 → 1.070 | 2/2 → 1/2 |
| +0.4 m/s starting 4 s into loss | 1.179 → 1.007 | 1.088 → 1.057 | 1/2 → 1/2 |

Both versions rejected the ten burst readings. Joint estimation helped sustained bias most, with a smaller benefit on delayed onset. Clean and burst position errors nearly doubled. Keep the baseline available and test a bias model that activates only on sustained independent evidence. These are two development seeds. Reuse across conditions and the coupling of onset with seed limit generalization.

### A different failure on fallback

In the delayed early run with joint estimation, the optimizer fell back at 28.6 s. The fallback requested −0.335 rad while the estimated actuator angle was −0.034 rad. The nonlinear screen skips large steering jumps. Lateral acceleration reached −3.705 m/s² at 28.7 s. The first, simpler trim also had a separate fallback-associated exceedance on late seed 5701 with delayed bias (3.089 m/s²).

A follow-up repeated both delayed joint runs with the nonlinear screen and a fallback-only steering limit of 0.02 rad relative to the estimated actuator angle. Braking stayed unchanged. The early replay reproduced the original commands up to tick 286 and the same pre-limit demand there. OSQP reported “solved inaccurate”. The limited command was −0.054 rad and lateral acceleration at that sample was −1.282 m/s². Route tracking RMSE rose from 0.996 to 1.043 m. The late route needed no fallback and reproduced exactly.

**Still open.** Seed 5700 breached the 1.5 rad/s² yaw-acceleration limit at 25.8 s, before the fallback, including on the clean baseline. The fallback change cannot prevent that earlier event. Test yaw and lateral acceleration together during steering transitions. The runs use an illustrative continuous course without intentional stops or traffic. No result certifies real-world feasibility.

## Why tracking got worse when the filter rejected slip

On early seeds 5600 and 5601 the vehicle already struggled with the turn after GPS returned. With clean readings the baseline controller had whole-route cross-track RMSE of 1.301 and 1.329 m. Rejecting the five corrupted readings gave 1.278 and 1.337 m. On those runs 66% and 86% of the summed squared cross-track error occurred in the ten seconds after GPS returned at 15 s. Omitting the five readings entirely produced identical commands, states, variance diagonals and path indices to rejection.

Trusting the slip shifted estimated position and changed the path index and control decisions. It also triggered five maximum braking demands. We isolated those effects with two simulation-only interventions. One imposed the same −5 m/s² demand after each rejection. The other integrated the rejected velocity residuals along estimated heading into a roughly 2.13 m shift, applied to planning only until the first accepted fix. In a turn that fixed displacement has both longitudinal and transverse components.

| Whole-route cross-track RMSE (m) | Trust slip | Clean | Reject | Reject + braking | Reject + position shift |
|---|---:|---:|---:|---:|---:|
| 5600 early | 0.605 | 1.301 | 1.278 | 1.271 | 0.945 |
| 5601 early | 1.118 | 1.329 | 1.337 | 1.310 | 1.266 |
| 5602 late | 0.625 | 0.498 | 0.463 | 0.517 | 0.668 |
| 5603 late | 0.748 | 0.607 | 0.602 | 0.626 | 0.739 |

Braking alone had little effect on early route error. The position shift recovered part of the apparent advantage of trusting slip. It reduced cross-track RMSE in the first ten seconds after GPS return from 2.65 to 1.86 m and 2.99 to 2.70 m. During the last seven seconds of loss it actually worsened 5601 from 0.72 to 1.12 m. Both late routes got worse with the shift. This is evidence of sensitivity to path selection and the ensuing feedback, with no general advantage to accepting bad measurements. The experiment does not separate the reference index, speed cap, covariance and optimizer response. The next tracking test should vary path preview and speed recovery after GPS returns while keeping the estimator fixed.

## Persistent speed bias

The four replays used +0.4 m/s for the entire ten-second outage. The extra channel, when enabled, was independent simulated ground speed with 0.15 m/s noise at 1 Hz. The wheel signal had 0.20 m/s noise at 10 Hz. The estimator did not see the fault label or its size.

| Measurement update | Outage position RMSE (m) | Whole-route tracking RMSE (m) | Speed inside nominal 95% interval |
|---|---:|---:|---:|
| Prior robust wheel | 2.261 | 0.714 | 22.5% |
| Wheel with bias state | 1.941 | 0.776 | 97.5% |
| Wheel and speed reference, direct fusion | 1.935 | 0.696 | 31.8% |
| Same inputs, joint bias estimate | 0.581 | 0.881 | 97.5% |

The wheel sees speed plus offset. At loss onset the speed prior is uncertain enough to absorb the shift. The wheel-only estimator widened its intervals but even estimated the wrong bias sign at the end of one replay. Joint estimation used the difference between the two speed observations and reduced position RMSE by about 70% compared with direct fusion of the same two channels. It improved position on every replay. Whole-route tracking worsened on the two early cases and improved on the late ones. This gain assumes access to a separate, unbiased sensor. A real sensor with correlated slip or shared calibration error needs its own validation.

The measurement correction includes a ninth bias state. Prediction still uses the eight-state UKF and approximately carries speed-bias correlation. Coverage counts correlated 10 Hz samples. All scripted fault onsets coincided with a reference observation when that channel was present. Vary that phase and test longer outages before drawing broader conclusions.

## The lateral acceleration breach

On late seed 5602 the original demand at 6.4 s assumed 7.66 m/s while the vehicle was moving at 9.12 m/s. A steering perturbation raised the demand from 0.070 to 0.133 rad. Holding the exact state fixed and rerunning one integration step gave 2.22 m/s² without disturbances, 2.27 with longitudinal noise alone, 3.22 with steering noise alone and 3.28 with both. GPS remained available until 15 s.

The first controller trimmed steering from a speed and actuator uncertainty estimate. It still reached 3.07 m/s² in closed loop. The second screened established turns, then projected 13 steering choices through the nonlinear bicycle model under two acceleration disturbances. It trimmed up to 0.03 rad. On the archived state the revised command produced 2.843 m/s² with both original disturbances. In the full route it also reached 2.843 m/s². Three earlier interventions changed the trajectory before that tick, so the isolated step provides the cleaner attribution.

All four revised clean replays met the 3 m/s² sampled lateral limit and the other route criteria. The 25 nonlinear evaluations all led to a trim. Mean tracking RMSE rose from 0.934 to 0.962 m. These are 10 Hz checks of simulated motion, with no continuous-time guarantee. Neither steering adjustment changes the reference MPC constraints. Both act on its output before command noise.


## Evidence and reproduction

The 48-run main batch tests the first steering trim, bias alternatives and slip diagnostics. The 24 additional runs test nonlinear steering, the planning displacement and paired new-seed cases. Two delayed-bias rechecks isolate fallback behavior after observing a new breach. The braking intervention followed rejections. On 5603 its altered trajectory triggered four braking overrides, versus five on the other three seeds. The fresh results above exclude the two follow-up rechecks.

Strict success requires reaching at least 98% route progress within 5 m of the endpoint, staying within the 5 m corridor and observing all seven physical limits at every recorded tick. The audit independently recomputes geometry and exposure, checks the timing and seeded noise of each measurement channel, validates control changes and verifies matched trajectory prefixes. Thirty local unit checks passed. Desktop workers ran concurrently, so these measurements support behavioral comparisons only.

[Per-route evidence](results/iteration3/routes.csv) · [Grouped results](results/iteration3/summary.csv) · [Fixed-state disturbance experiment](results/iteration3/event.json) · [Run manifests](results/iteration3/manifests.json) · [Reproduction and variant key](experiments/README.md) · [Perception analysis](experiments/iteration3/BIAS.md) · [Steering analysis](experiments/iteration3/LATERAL.md)
