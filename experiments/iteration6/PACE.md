# Post-fix speed policy

## Where the time went

Compare the 16 archived guard cases on seeds 5800 and 5801 against the old baseline, substituting the targeted centering replay for early 5800 delayed bias. Group the 0.1 s ticks by estimated nearest path index. About 1.24 s of the 1.89 s mean duration difference accumulated at indices 380 and above. This is a coarse localization on one path using controller indices. A different distribution of controller indices can also reflect tracking error. The policy does not reference these indices as triggers.

The 12.5 m/s ceiling could explain only part of the difference. It never bound on late returns in this group. Around the later slowdown the upstream cap was about 5 m/s. In early 5801 clean the estimated speed fell to 0.61 m/s with a cap of 5.4 m/s while the controller requested −2.87 m/s². In early 5800 clean a different slow section near the end featured sustained positive acceleration requests. Raising a cap alone cannot directly recover all of these losses.

## Candidate

Use Pace in place of the earlier post-fix release plus straight speed ceiling. Keep the existing estimator, guidance and physical guards. Until a fix is accepted or when GPS is lost again, return the upstream cap exactly. No result can exceed that cap.

* During recovery, keep the previous Release calculation as the starting point. With low horizontal uncertainty, moderate yaw rate and steering, allow a higher target based on 1.45 m/s² and the maximum mapped curvature over the greater of 8 m or 1.5 seconds of travel. The extra allowance tops out at 6.25 m/s with a catch-up rate of 2 m/s². This limits the additional allowance only. The existing release can still return a larger value.
* On a straight with low yaw and steering, reserve two speed standard deviations plus the positive velocity contribution estimated from the 0.25 s actuator time constant. Clamp the resulting ceiling to 12.5–13.75 m/s. Retain 12.5 m/s elsewhere. This heuristic can reserve less than the formula indicates if the floor binds. It does not guarantee a maximum realized speed.
* On gentle mapped segments, if the estimated speed plus 1.5 standard deviations is already below the upcoming minimum, cap the reference at that minimum when the nominal profile drops by more than 0.25 m/s. Require the minimum to be at least 3 m/s and low yaw and steering. The rolling reference applies a negative nominal speed gradient when its sampled speed falls below the cap. A flat reference suppresses this term for covered samples. The rest of the MPC remains free to command braking. The preview does not cover every future horizon sample. Set Pace(flatten=False) for a separate ablation.

## Evidence and evaluation

Three command-level tests cover activation, renewed loss, acceleration headroom, profile flattening, uncertainty and respect for upstream caps. An offline calculation on 40 saved histories used the geometric route speeds and the diagonal covariance available in the archives. Every pre-fix cap remained identical and every result stayed positive and at or below the upstream limit. The 16 original histories showed 272 increases below the old ceiling, 307 near the ceiling and 159 reductions. Of those reductions, 100 were near the final slowdown and concentrated in the four early 5801 variants. These counts are approximate because the desktop controller uses full covariance and body-axis reference speeds. The fixed histories cannot establish closed-loop gains.

Compare matched cases against the centered guard and record route duration, stop and low-speed time, tracking over the first 40 m, time beyond 2 m, corridor exits, actual physical limits and solver fallbacks. Test acceleration assistance separately to distinguish changed feedforward from direct longitudinal action. Keep seed 5903 twice in the early-return yaw regression checks with burst and delayed bias. Count shared-seed cases as correlated.

## Timing of the combined intervention

The immediate speed experiment changed tracking on the first bend. The delayed experiment and final candidate keep the old planning cap until 100 control ticks have elapsed since the accepted GPS fix and the route index has advanced at least 45 m along the mapped path. The new policy runs in parallel during that time to preserve its internal state. Its early speed increases do not reach the controller. The progress trigger is an estimate. Scoring uses actual travel independently.

On a slow, gentle straight with low steering, small lateral and heading errors and an existing positive demand, [drive.py](drive.py) can add acceleration up to 1.5 m/s². It reserves one speed standard deviation and a quarter-second of positive acceleration before computing the deficit to the current speed cap. The target is limited to 2.85 m/s². Higher existing requests are left intact. Braking, coasting and restart demands are left intact. Neither controller changes the plant limits or course completion test.
