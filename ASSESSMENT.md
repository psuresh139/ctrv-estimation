# What to build next

**Keep the five-state tracker as a fast test bed. Use the eight-state bicycle to evaluate physical constraints.** The most useful next control experiment is a recovery policy that reduces speed when position uncertainty grows and replans the remaining path after GPS returns. The evidence for this priority is the gap between estimation gains and route completion.

## What is already strong

The original `CTRV_control2/notebooks/project.ipynb` connects a five-state extended Kalman filter (EKF) to time-varying linear quadratic regulation (LQR). Its code cells 32, 39, 41 and 43 show the filter, linearization, Riccati sweep and simulation. The notebook advances its chosen reference index by at least one and measures distance to that reference point. This mixes progress error with lateral error. The older extracted Python copies also use different motion equations. Use them for provenance.

The tracked package in `ctrv_control` at `ffde3cc2` provides the numerical reference. Its 94 tests passed on an isolated export. It already has curvature-aware retiming, controlled quadrature, separate noise streams, an unscented Kalman filter (UKF), solver diagnostics, checkpoints and two model predictive controllers. Its archived confirmation results were not rerun. The package also contains historical copies in sibling folders. Avoid importing those through a broad Python search path.

| Layer | Delivered here | Boundary |
|---|---|---|
| Estimation | Native EKF and UKF, missing observations, full covariance, three gate policies | Position and heading selectors only. No bias state or wheel-speed sensor |
| Control | Native finite-horizon LTV-LQR, precomputed gains, two input costs | Clipping an unconstrained optimum does not solve constrained MPC |
| Simulation | Native 10 Hz feedback loop, deterministic replay, two retimed routes, threaded trials | Forward-only kinematics can still produce impossible speeds and yaw rates |
| Bicycle | Native batched propagation for bounded command moments | Python retains MPC, constraints, filter, quantiles, solver, path and diagnostics |

The five-state input is longitudinal and yaw acceleration. The bicycle input is longitudinal acceleration and steering demand, with actuator dynamics. Their tracking scores and physical violations are not interchangeable.

## What the trials show

The two suites contain **7,680 evaluated runs**, half fixed-trajectory filter replays and half feedback simulations. Execution failures were zero. **None of the 3,840 feedback runs met strict success** across the entire route. A successful endpoint can conceal an earlier departure or limit violation.

### 1. Suppressing GPS outliers can delay recovery

Mean run-level EKF position RMSE in metres on the original COTA-inspired route, 40 paired seeds per column. The first study uses identical observations and controls across filter variants.

| Sensor case | Accept all | Joint 99% gate |
|---|---:|---:|
| Nominal | 0.578 | 0.592 |
| GPS outliers | 2.556 | 0.607 |
| 10 s GPS outage, compass available | 6.294 | 10.217 |
| 10 s loss of both sensors | 21.952 | 42.916 |
| Constant GPS bias | 3.657 | 3.660 |
| Four times the assumed process covariance | 0.715 | 20.637 |

Raw nominal GPS RMSE averaged 1.406 m. Estimated position improves in ordinary noise, yet a persistent bias survives both gates. Once a joint innovation is rejected, the current compass reading is discarded too. Underestimated covariance can make subsequent good measurements look implausible.

The follow-up uses fresh seeds and a second policy. Update heading unconditionally, then apply a 99% two-dimensional gate to GPS using the resulting covariance. The synthetic compass has Gaussian noise and no injected gross faults. This assumption needs an explicit fault test before adopting the policy.

![Forty matched EKF replays on the COTA-inspired route under process noise mismatch](results/gating.png)

On the noise mismatch replays, mean EKF position RMSE fell from **24.64 to 2.51 m**. The paired change was −22.13 m with a descriptive 95% interval of [−36.55, −9.74]. The median moved only from 0.87 to 0.78 m. The large mean gain came mostly from reducing severe failures. The 95th percentile fell from 128.63 to 13.90 m. The average longest consecutive GPS rejection fell from 7.09 to 1.54 s. Slalom mean RMSE also fell, from 14.67 to 0.78 m.

**Limits of the result.** With both sensors absent for 10 s, the same change raised COTA replay error from 43.13 to 53.79 m. In noise mismatch feedback, COTA completion changed from 8/40 to 9/40, slalom stayed at 5/40, and slalom cross-track RMSE rose from 19.04 to 19.41 m. Keep both policies available. A sensor-specific update alone does not resolve loss of control.

### 2. A larger input penalty trades tracking for fewer violations

COTA feedback with the joint-gated EKF, 40 seeds per cell. R is the original LQR control cost. The 4R variant multiplies both input penalties by four.

| Case | Cost | Completed | Mean cross-track RMSE | Steps violating a physical limit | Clipped steps |
|---|---|---:|---:|---:|---:|
| Nominal | R | 39/40 | 1.095 m | 33.93% | 35.03% |
| Nominal | 4R | 37/40 | 1.460 m | 31.47% | 21.44% |
| GPS outage | R | 28/40 | 7.674 m | 48.00% | 43.82% |
| GPS outage | 4R | 29/40 | 9.301 m | 44.77% | 32.75% |

Nominal paired changes were +0.365 m [0.334, 0.394] in tracking error and −2.46 [−3.32, −1.61] percentage points in violations. During GPS loss the change in tracking error was +1.63 m [−0.47, 4.07]. There is no general winner. Changing EKF to UKF under the original R changed mean outage tracking RMSE by just −0.010 m [−0.048, 0.013] here.

The original R outage cell had median cross-track RMSE 2.68 m and 95th percentile 38.74 m. One trajectory reached a kinematic lateral acceleration proxy above 1,390 m/s². Such values show divergence beyond the model's useful range. They cannot be interpreted as vehicle performance. The notebook's seed 2000 illustrates this failure. Keep these rows in the denominator and separately evaluate time to first envelope exit on the bicycle model.

## How to read the evidence

- **Design.** Development seeds 2000–2039 and follow-up seeds 3000–3039. Each suite crosses two paths, six scenarios, 40 seeds, two estimators, two modes and two settings. Repeated checks of the same rows are counted once. These are exploratory synthetic trials, with one fixed outage window and two known routes.
- **Routes.** COTA-inspired soft waypoints, 374.2 m and 46.4 s. New alternating slalom, 316.2 m and 37.1 s. Python retimes the splines offline. Perturbations start from the reference truth and the same offset estimate as the reference implementation.
- **Faults.** GPS noise is 1 m per axis, compass noise 5°. Outages cover observations in [15,25) s, exactly 100 samples. Outliers add independent 20 m standard deviation per GPS axis on 5% of observations in expectation. Bias adds (+3, −2) m. Mismatch doubles the standard deviation of the plant process noise only.
- **Pairing.** Replay uses truth feedback to keep truth, controls and observations identical, checked elementwise. Ignore replay control metrics when comparing controllers. Feedback uses estimates for control with shared underlying draws. Process draws use a fixed body-frame square root of the original covariance. This preserves the law while avoiding eigenvector sign changes. Seed numbers alone will not reproduce the old Python trajectories.
- **Scoring.** Position RMSE is the root mean squared Euclidean estimation error. Cross-track error uses distance to the nearest point on the reference polyline. Completion requires final projected progress ≥98% and endpoint error ≤5 m. Strict success also requires staying within 5 m throughout and zero physical violations. Physical checks include 15 m/s speed, 3 m/s² lateral acceleration, 0.6 rad/s yaw, 35° equivalent steering and 45°/s steering rate. Actual commands are bounded to [−5,3] m/s² and ±1.5 rad/s². Severity integrates positive lateral excess over time. Missing readings are excluded from innovation statistics. NEES and NIS are divided by their applicable state or measurement dimensions.
- **Uncertainty.** Reported means average per-run scores, including incomplete routes. Intervals are percentiles of 5,000 paired seed resamples within each cell. No correction for multiple comparisons. Tail estimates from 40 seeds are imprecise. Neither route is a hardware validation or a holdout of unseen geometry.

## Numerical acceptance and performance

**CTRV passed the tested comparison.** Eight Python/C++ trace pairs cover both filters, nominal, GPS faults and prediction-only intervals. They share realized Python disturbances including any speed projection. Across 3,712 transitions the maximum applied-command difference was 3.73 × 10⁻⁶, and gate decisions and dimensions agreed exactly. Each numeric element uses absolute plus relative tolerance of 5 × 10⁻⁵ + 10⁻⁵ |reference|. Peak absolute covariance difference was 6.62 × 10⁻⁴, within the relative allowance. Additional tests check the noise factor, branch cuts, braking, Riccati stationarity, projection and rejected GPS updates.

**Bicycle feedback failed the tested comparison.** For each 20-stage horizon the port evaluates 81 perturbed commands plus a nominal one per stage. Scalar and batched calls on 120 identical live inputs differed by less than 6 × 10⁻¹⁵ in the mean shift and 9 × 10⁻¹⁶ in covariance. Nevertheless, all four 60-step paired UKF/uncertainty runs exceeded the original 10⁻⁵ absolute plus 10⁻⁵ relative tolerance. Peak command difference reached 0.00539 in native units on seed 702. Solver iteration counts changed, but fallback decisions agreed. This isolates the discrepancy to behavior after the small numerical differences enter feedback. It does not identify a single cause. Preserve the failure and compare identical QP data, quantile bases and warm starts at the first differing tick before promoting this adapter.

| Timed workload on the local Mac | Baseline | Alternative |
|---|---:|---:|
| 128 EKF/LQR routes | 104.36 ms, one CPU worker | 29.11 ms, four workers |
| 128 UKF/LQR routes | 125.47 ms, one CPU worker | 34.46 ms, four workers |
| Bicycle command moments, 20 stages, friction 0.9 | 15.75 ms, Python | 4.83 ms, C++ |
| Bicycle simulation, mean of four 60-step runs | 3.90 s, Python | 2.91 s, experimental adapter |

CPU route timings are warmed medians over 11 batches including the NumPy interface and trace generation, excluding reference construction, gain design, RNG and scoring. Final truth was checked against serial execution. Isolated moment timings are medians over 30 alternating calls per implementation. Integrated timing includes the simulator and summary after path preparation, on the first six nominal seconds only. These figures are machine-specific. Faster bicycle timing is provisional given the trace discrepancy.

## Next experiments in priority order

1. **Recovery under GPS loss.** On the same bicycle plant compare the existing baseline, speed-only MPC and combined policy. Add speed observations as a separate ablation to identify longitudinal drift. Vary outage onset across a turn, a straight and braking. Log time until GPS is accepted again, time to sustained tracking within 2 m, first constraint exit, excess per metre, route completion, fallback, normalized estimation error and controller deadline misses. Mark recoveries never achieved as censored. Use the same seed, fault schedule and route for every policy.
2. **Control comparison.** Expose the bicycle controller's existing fallback gain as a standalone actuator-aware LQR policy with its own rolling reference. Compare at identical limits and time budgets. Record the last physically plausible state when the model diverges. Keep the five-state and eight-state leaderboards separate.
3. **RTX 3060 pilot.** First resolve the bicycle discrepancy or limit GPU work to fixed-input validation. Rebuild the CPU baseline on the GPU host. Start with one independent rollout per command perturbation, 20 × 82 trajectories per horizon, then reduce shifts and covariances per stage. Batch 1, 8, 32 and 128 horizons. Keep the sequential RK4 substeps within each trajectory. Consider the 512-point acceleration quantiles second. Leave OSQP and the time-recursive filter on CPU initially.
4. **Adoption test.** Compare FP64 first, then test mixed precision separately. Report cold start, warmed kernel duration, transfer-inclusive p50/p95, full simulation throughput, memory and 100 ms controller deadline misses. Include host transfers, synchronization and identical output requirements in end-to-end timing. Reject an implementation that changes gate or fallback decisions on the reference suite, violates hard bounds or fails numerical replay. For online control require lower end-to-end p95 as well as accuracy. For offline simulation compare against the best same-host multithreaded CPU run. No CUDA execution or GPU speedup is claimed.

[Build and reproduce](README.md) · [CTRV parity](results/parity.json) · [Bicycle parity](results/bicycle.json) · [Vehicle timing breakdown](results/vehicle_profile.json) · [CPU scaling](results/throughput.json)
