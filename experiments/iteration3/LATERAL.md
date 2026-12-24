# Steering headroom experiment

## Failure reconstruction

In the archived late 5602 clean guard run (round2-0a6e279), the action at 6.4 s produced 3.283 m/s² lateral acceleration at 6.5 s. This preceded the late GPS outage. Estimated forward speed was 7.661 m/s against 9.117 m/s actual. Requested steering was 0.0702 rad and the perturbed command reached 0.1331 rad. The previous tick also received a positive steering disturbance. The MPC requested braking at −2.96 m/s² and the perturbed command was +1.38 m/s². The simultaneous discrepancies rule out attributing the event to steering demand alone.

## Candidate

Run Lateral after Guard and before actuator noise. Preserve the resulting demand in command history and estimator prediction. No reference path, truth, seed, GPS schedule, or future measurements enter this adjustment.

The monitor projects the incoming steering demand through one tick of first-order steering lag, using gain g = 1 − exp(−DT/τ). Steering variance propagates as (1 − g)² P₇₇ + g² R, where R is the model's steering command variance. Use the estimated speed plus two standard deviations and reserve 2.576 steering standard deviations. Invert the quasi-static bicycle relation |aᵧ| = v² tan(|δ|)/L for a steering target given the smaller of 3 m/s² and μg₀, where g₀ is gravitational acceleration. The signed pre-trim stress value is logged as predicted_ay.

Only trim when estimated yaw rate and steering actuator angle both agree with the command direction by more than two standard deviations. Skip large actuator discrepancies above the one-tick travel limit. Limit steering reduction to the smaller of 20% of demand and 0.2 rad/s times DT. Never change acceleration or reverse steering. This bounds the correction relative to the incoming command. It does not enforce a separate hard inter-tick demand slew bound.

These margins are exploratory. They do not establish a joint probability guarantee. The projection ignores tire slip, coupled braking forces, rate saturation, and changing speed within a tick. The actuator model still enforces physical slew. A correction can leave the estimated stress above the target or introduce understeer.

## Static checks and desktop evaluation

Applying the rule to archived beliefs and demands without advancing any vehicle changes the 6.4 s request from 0.07023 to 0.05637 rad, with incoming stress 3.207 m/s². It acts on 54 of 641 archived ticks for this run and 38 to 52 ticks in each other clean guard trace. The first change precedes the event, so actual closed-loop behavior must be measured separately.

Pair the existing guard against guard plus Lateral with the same sensor policy, scenario, seed and disturbances. Compare peak and integrated lateral excess over the full trajectory and at the event, other physical violations, corridor excursions, completion, tracking RMSE, solver fallback, and runtime. Count additional misses even if this development case improves. Evaluate fresh seeds independently.
