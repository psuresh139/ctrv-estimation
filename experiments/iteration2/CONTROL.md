# Control review and ablations

The archived early 5401 recover_tight_wheel run is a development case. Its initial steering demand moved from about −0.038 to −0.22 rad, and the initial lateral excursion reached about −3.74 m/s² against a 3 m/s² envelope. Later the progress index stalled at 383. The estimator reported near-zero speed with a cap above 5.3 m/s, while the controller kept requesting about −2.82 m/s². The terminal position error was 40.14 m.

The MPC bounds commands and softens predicted state envelopes. Its cap is an upper bound. Neither a successful solve nor a positive cap guarantees forward motion. A moving-reference linearization can disagree with the nonlinear plant at zero longitudinal speed, where the plant prevents reverse motion. That is a hypothesis about cause. The logs establish persistent braking, not the underlying optimizer failure.

## Replay protocol

Create one Guard per trajectory. Pass the last returned demand as previous, starting with the initial actuator values. Apply after optimization, before command noise. Keep the original MPC, sensor draws, cap and grip schedule fixed for paired comparisons.

* Use startup alone to hold initial steering for one tick, then limit demand slew to 0.2 rad/s through the first second. The target uses a 2.7 m bicycle wheelbase and a lateral budget of min(2, 0.4 μg) m/s². Compare realized initial lateral and yaw excursions, tracking and completion. The target is approximate and the slew limit takes precedence.
* Use anti_stall alone to preserve the failed prefix. Require five consecutive near-stationary brake requests with low uncertainty, low angular and lateral motion, adequate cap and grip. Apply a 2 m/s² acceleration floor with steering demand limited to ±0.15 rad for up to three seconds. Cancel on gate loss, including estimated speed reaching 1.5 m/s. Rearm at 2 m/s. Check recovery of progress, repeated stalls, corridor departures and terminal error.
* Test both together separately. A changed startup can bypass the original stall. Log launch and actual modifications separately. Compare across additional seeds before considering adoption.

These overrides are exploratory and limited to a synthetic continuous-motion circuit with no intentional stops. A speed cap cannot authorize movement in traffic. The modified demand bypasses MPC predictions, so its slack does not certify realized feasibility. Evaluate realized accelerations, steering rates, tire utilization and deadline misses independently.
