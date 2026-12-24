# GPS loss, stationary braking and RTX 3060 feedback

**Carry the startup steering limit into the next simulation study.** It eliminated the first-second violations on four fresh seeds. Keep the wheel outlier filter available for slip tests. It cut position error by 68% during the burst trials, while mean path-tracking error rose 19%. Keep the restart override confined to the synthetic course where stopping is never required. Keep the original Python controller as the numerical reference.

![Startup, restart, paired position errors and revised feedback](results/iteration2/overview.png)

## What the controls review found

The baseline combines GPS recovery, uncertainty tightening and an independent speed measurement. The optimizer can obey its command limits and still produce a trajectory outside the vehicle's state envelope. The new guard acts after the solve, before command noise. The estimator and the next controller tick use the changed demand. MPC slack therefore describes the original solve. We score realized motion.

**Known failure, early seed 5401.** The rerun reproduced the archived states, commands and variance diagonals exactly. The restart-only version kept the same first 543 commands and identical states through 54.3 s. After five confident near-stationary braking ticks it replaced a −2.82 m/s² request with +2.00 m/s². The override was active for 26 ticks. That version finished at 66.4 s with 4.95 m endpoint error, retaining the original first-tick violation. The baseline timed out at 92.8 s with 40.14 m remaining to the endpoint. With startup limiting enabled, the route finished at 63.2 s with zero violations and no restart. The separate restart replay provides the evidence that the stalled vehicle can move again. There is only one such failure case.

**Fresh clean runs.** The startup guard holds the initial steering demand for one tick, then limits its rate toward a grip- and speed-dependent target through the first second. Mean first-second peak lateral acceleration fell from 3.78 to 1.77 m/s². The four baseline routes had five violating ticks in total, including one startup tick each. The guarded routes had one violating tick in total and none in the first two seconds. No fresh trial engaged restart.

**Remaining violation.** On late seed 5602 at 6.5 s, lateral acceleration reached 3.28 m/s² with the guard and 3.25 m/s² without it. The limit is 3 m/s². GPS loss started at 15 s, so wheel fusion could not influence this excursion. This one exposure recurs across all variants of this seed. Next, replay the approach to this turn with a steering-rate constraint inside the MPC and inspect the first binding state and tire forces. Include reduced-grip turns before drawing wider conclusions.

## What the perception review found

Four fresh seeds produced 28 paired runs. Seeds 5600 and 5601 lost GPS at 5 s, and 5602 and 5603 lost it at 15 s. Each outage lasted 10 s at 10 Hz. The same seed supplies the same plant and sensor draws. Each row averages four runs, with equal weight. The four replays of seed 5401 are excluded. Outage onset and seed are confounded across groups. This small development sample gives no estimate of rare-event rates.

| Wheel input | Controller and fusion | Position RMSE during loss (m) | Whole-route cross-track RMSE (m) | Strict passes |
|---|---|---:|---:|---:|
| Clean | Original | 0.569 | 0.959 | 0/4 |
| Clean | Guard, standard | 0.556 | 0.934 | 3/4 |
| Clean | Guard, robust | 0.556 | 0.934 | 3/4 |
| Slip burst | Guard, standard | 1.706 | 0.774 | 3/4 |
| Slip burst | Guard, robust | 0.550 | 0.920 | 3/4 |
| Persistent bias | Guard, standard | 2.261 | 0.713 | 3/4 |
| Persistent bias | Guard, robust | 2.261 | 0.714 | 3/4 |

All 28 finished. Strict success requires at least 98% progress, an endpoint within 5 m, no corridor departure beyond 5 m and no physical violation. Seven routes each used a single solver fallback. No timing conclusion follows from this concurrent run.

* **Slip.** Five readings starting 3 s into the outage were increased by 4 m/s. The robust filter tapers influence between three and five predicted standard deviations and rejects at five. It rejected all 20 corrupted readings, rejected no clean readings and downweighted one of 400 samples on clean routes. Position error fell on every burst pair. Tracking worsened on the two early pairs and improved on both late pairs. On seed 5601 the time to stable recovery rose from 0 to 8.2 s, also seen on the clean guarded route. Recovery begins at the first of 20 successive ticks within 2 m for both tracking and position after an accepted fix.
* **Bias.** Adding 0.4 m/s throughout the outage caused no outright rejection. Only 22.5% of true speeds fell inside the filter's nominal 95% marginal intervals, versus 96.25% on clean guarded runs. The error persisted even when individual innovations were small. These samples are correlated. Next, estimate wheel bias while GPS is available and test uncertainty growth through loss, including bias that starts after GPS disappears. An independent velocity observation would help distinguish slip from real acceleration.

The measurements are simulated body speed with 0.20 m/s noise and scripted additive faults. A real wheel, slip dynamics, intentional stops, traffic and obstacles remain outside this model. All overrides are opt-in experiments.

## What changed on the RTX 3060

The desktop GeForce RTX 3060 (driver 610.88) computed bounded command moments for each 20-stage horizon. Estimation, optimization and feedback stayed on the CPU. This run tested numerical agreement. Use the [previous isolated timings](RECOVERY.md) for performance. CPU workers and the extended GPU experiment overlapped.

* **Reproduction.** Using the symmetric covariance root on seed 702, a 6.66 × 10⁻¹⁶ difference in the first normalized soft bounds reached OSQP. Its other recorded inputs agreed at that tick. Solver iteration counts first differed on tick 14. Nine command components exceeded the unchanged 10⁻⁵ absolute plus 10⁻⁵ relative tolerance, starting at tick 26.
* **Revised formulation.** Both backends moved the soft upper bounds inward by at most 10⁻⁹ on a common grid. Hard actuator bounds were unchanged. With the symmetric root and this adjustment, all four six-second CPU and GPU command traces matched exactly, without fallbacks. On seed 702 the adjusted CPU still differed from the unadjusted symmetric CPU in nine command components, by up to 0.000309.
* **Outage challenge.** On fresh seed 5604 the revised CPU and GPU agreed exactly through 180 ticks, including the 5–15 s loss, five slip samples and GPS return. Both rejected all five and accepted GPS immediately. Both achieved 0.325 m outage position RMSE and 0.914 m cross-track RMSE. The same guards and wheel filter with the original Python sampling and bounds gave 0.327 m and 0.895 m. Across those formulations, 333 of 360 command components differed beyond tolerance, starting on tick 3. Peak absolute demand differences were 2.33 m/s² and 0.0684 rad. This comparison changes both the sampling root and the bound treatment. It cannot assign the difference to rounding alone.

Keep CUDA for fixed-input moment benchmarks and the revised formulation for research. A dispatch change to the original controller still needs original-policy agreement. An intentional controller change needs fresh tests of constraint coverage, tail errors, completion and end-to-end latency.

[Short comparisons](results/iteration2/parity2.json) · [Outage comparison](results/iteration2/outage.json) · [Solver details](experiments/cuda/PARITY2.md)

## How to check the result

The Mac was used for development, 15 unit checks, independent scoring and plotting. The Ryzen 7 5700G desktop ran the simulations in WSL. The published evidence includes the run matrix, dependency versions, scores and compressed traces. The laptop audit recomputes the route geometry, recovery window, physical exposure and command bounds. It checks every nonlegacy wheel noise draw against the seeded stream, verifies the archived stalled run and compares all three trajectories from the GPU outage challenge. The short CUDA file contains paired differences and solver inputs summarized per tick for seed 702.

[Reproduction guide](experiments/README.md) · [Run matrix](results/iteration2/manifest.json) · [All 32 runs](results/iteration2/runs.csv) · [Fresh-seed summary](results/iteration2/summary.csv) · [Control review](experiments/iteration2/CONTROL.md) · [Perception review](experiments/iteration2/PERCEPTION.md)
