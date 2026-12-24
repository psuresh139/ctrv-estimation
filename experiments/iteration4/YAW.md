# Reversal yaw screen

## Development case

In the archived early 5700 delayed run with fallback limiting, action 257 at 25.7 s preceded an end-of-step yaw acceleration of +1.5581 rad/s² at 25.8 s. The value comes directly from the tire moments at stored state 258. The configured limit is 1.5 rad/s². The solver's only fallback occurred later at action 286.

The estimated steering actuator had crossed to +0.0069 rad while estimated yaw rate remained −0.0437 rad/s. Requested steering was +0.04546 rad. The realized perturbation was +0.07536 rad, approximately 3.37 nominal command standard deviations. True steering had yet to cross zero. These observations motivated a separate reversal screen. Only the estimated state, uncertainty and demand history enter the intervention.

## Rule

Apply after Shield and before the existing fallback limiter. Let s denote the incoming steering sign. Require the preceding command and estimated actuator to point in the new direction while yaw remains opposite. Only act when the request would increase steering beyond the actuator estimate. This avoids modifying a command that is already unwinding.

Use the linearized front and rear tire moments with speed and lateral velocity held constant. For yaw rate r and steering angle δ, the local equation is

    dr/dt = −a r + b δ + c vᵧ
    a = (C_f l_f² + C_r l_r²) / (I v)
    b = C_f l_f / I
    c = (C_r l_r − C_f l_f) / (I v)

Steering relaxes toward demand with rate λ = 1/τ. Over interval h the initial yaw acceleration decays by exp(−a h), and the demand gap adds a term proportional to

    G = b λ [exp(−λ h) − exp(−a h)] / (a − λ).

The implementation takes the continuous limit when a = λ. Stress speed by +2 estimated standard deviations, residual yaw by one standard deviation in the old direction and steering demand by 3.5 nominal standard deviations in the new direction. The diagnostic risk is the nonnegative directional stress estimate in rad/s² before trimming, zero outside the reversal gate. If it exceeds the yaw acceleration limit, invert G toward 95% of the limit. Cap the change at 0.02 rad per demand and never trim past the actuator estimate. Preserve the longitudinal request.

## Evidence and limits

An algebraic pass over the 20 archived Shield and Shield-plus-bias trajectories in extra-1697982 and two fallback-limited trajectories in fallback-12bd02d would change 120 of 13,157 original commands. These trajectories reuse seeds. This count measures intervention scope on fixed histories. In early 5700 delayed limited, actions 11, 245, 257, 270, 277 and 280 qualify. At action 257 the score is 1.643 rad/s² and the adjusted demand is +0.02546 rad.

The stress settings are development choices. They give no probability guarantee. Tire saturation, actuator slew limits, evolving lateral velocity and friction coupling are omitted from the local calculation. Some flagged actions were already safe. Check paired desktop replays for the first changed command, measured tire moments, route and outage tracking, new violations, solver fallback and completion. Repeated faults on seed 5700 share the same disturbance. Report fresh seeds separately.
