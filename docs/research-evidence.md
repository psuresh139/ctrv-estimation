# Research evidence and limits

The native export comes from revision `86637c02adfd2cbd1aa4a8b947fa62b4eb7e127a`. The included 10 Hz slalom comes from explicit synthetic waypoints.

- **Estimation and tracking.** In the earlier simulated process-noise mismatch case, compass-first gating reduced mean position RMSE from 24.64 m to 2.51 m. Under simultaneous GPS and compass loss, it increased from 43.13 m to 53.79 m. The original native feedback experiment also recorded zero strict passes in its 3,840-run suite.
- **Cross-language parity.** The historical check covered 3,712 transitions. A fresh optional PBS comparison found an out-of-tolerance UKF difference during GPS loss with compass still available. Covariance differed first, followed by trajectory scores. Gate decisions and observation dimensions agreed. The runnable release validates the native implementation.
- **Eight-state research.** Native command moments agreed with the Python reference at individual evaluations, but replacing the reference changed the feedback trace. A separate CPU eight-state benchmark had four fresh paired passes in both variants and averaged 0.90 s faster for the revised policy, mostly from one slip case. None of those four exercised the new braking check. Two earlier pre-outage lateral-acceleration failures remain unresolved. The [archived overview](archived-iteration6.png) covers an earlier fresh cohort and the original yaw cases and omits the later four-pair confirmation.

The separate eight-state Python MPC stack and its full study harness are outside the runnable release. No physical vehicle performance is established.
