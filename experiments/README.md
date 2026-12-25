# Desktop experiment guide

These programs use the original eight-state Python bicycle, UKF and OSQP tracker under `reference/ctrv`. The baseline MPC enforces hard command limits and soft predicted state envelopes. Every simulation propagates the same actuator dynamics, combined tire limits, Gaussian command disturbances and GPS/heading errors. The new control loop is in `recovery/sim.py`. See the project-level study report for results.

## Reproduction on the desktop

The Mac is the editing checkout. Commit changes there and run `./desktop sync`. For desktop work use `./desktop shell` and run the commands below from the WSL source root. Use a separate worktree or fixed snapshot if you plan to edit concurrently. The recorded runs used immutable per-commit exports of the private desktop repository. The two Python environments serve different purposes. The shared GPU environment is unchanged. The control environment contains the packages pinned in `experiments/requirements.txt`.

```bash
source tools/wsl-env.sh
export REVISION=$(git rev-parse HEAD)
export CPY="$CTRV_HOME/deps/control-py312/bin/python"
export PYTHONPATH="$PWD/experiments/reference:$PWD/python"
export OMP_DYNAMIC=false OMP_WAIT_POLICY=PASSIVE
export LD_LIBRARY_PATH="$PWD/build:${LD_LIBRARY_PATH:-}"
run=$(mktemp -d "$CTRV_RUNS/trials-XXXXXXXX")
echo "$run"

"$CPY" experiments/recovery/run.py "$run/base" --workers 6
"$CPY" experiments/recovery/run.py "$run/extra" --workers 6 --extension
"$CPY" experiments/audit.py "$run/base" "$run/tables" --extension "$run/extra"
```

For a new host, create the isolated environment with `python3 -m venv "$CTRV_HOME/deps/control-py312"` and `"$CPY" -m pip install -r experiments/requirements.txt` once. CUDA benchmarks require a compatible NVIDIA device, nvcc, OpenMP, GCC and Eigen. The current CUDA build targets the desktop RTX 3060 (sm_86).

### GPU measurements

Run after the CPU workers exit. The recorded timing input is bundled so these tests can run without a new control suite. `run.sh` writes results before exiting nonzero if the original feedback tolerance fails. Keep the failed comparison. Run the other probes individually.

```bash
trace=results/rtx3060/late-5400-recover.npz
experiments/cuda/run.sh "$trace" "$run/rtx"
"$CPY" experiments/cuda/chunks.py "$trace" "$run/chunks.json"
"$CPY" experiments/cuda/sensitivity.py "$run/sensitivity"
```

The CUDA library is a synchronous benchmark adapter with one reusable workspace, not a concurrent service. It only supports the default vehicle at 0.1 s and 9 × 9 command quadrature. One block per stage propagates 81 disturbed commands and a nominal command, performs 10 RK4 substeps per trajectory, then reduces the mean and covariance. The original warm-started QP, UKF and sensor processing remain on CPU. No control policy uses future GPS availability.

- `gpu.json` includes raw wall times and device events. Backend key 0 denotes CUDA. Other keys are CPU thread counts. Use wall times for comparisons. On this WSL run some CUDA event durations exceeded corresponding host wall times. Treat the device-only clock as diagnostic.
- `feedback.json` compares Python and CUDA under the original projected quantiles. Seeds 701–704 cover the first six nominal seconds only. A changed action can alter later states and execution times.
- `shadow.json` compares two independent controller workspaces driven by the same estimates and reference horizons. `sensitivity.json` records changes to the projected acceleration bounds. `symmetric_feedback.json` compares the alternative sampler against itself on Python and CUDA. It is a different controller evaluation.
- The control audit checks every expected job, recomputes cross-track distances exhaustively, checks physical exposure, hard commands, gate recovery and timing masks, and produces per-run and paired CSVs. Recovery is recorded at the beginning of 20 successive qualifying ticks. A failure to recover is blank, never zero. Summaries average per-run metrics with equal weight. Contrasts use the exact same seed and outage onset. The three seeds are reused across onsets.
- On the laptop, use `./desktop get RUN_NAME` for the printed top-level run name, then unpack the returned tarball in a fresh folder. Regenerate the figure with `python experiments/plot.py` after installing the root plotting dependencies. Data in `results/` are the recorded study, independent of any new run folders.

### Recorded revisions

| Revision | Work |
|---|---|
| 31c4940 | Original six policies, 36 trials |
| 09f4b7b | Three additional tightened variants, 18 trials |
| ecd34ff | Initial CUDA low-friction discrepancy |
| a891119 | Stable residual-grip formula |
| be8aef1 | 20-repeat timings and original feedback probes |
| 7afc803 | Large-batch subdivision experiment |
| 2ec3b13 | Matched-input diagnosis and symmetric-root probe |

The core `tests/audit.py` protects the older five-state studies. Those manifests remain unchanged. All new source sits under `experiments/`.

## Control and perception review

Use the WSL environment variables above with a fresh run directory. These are development experiments on a continuous course without traffic, planned stops or obstacles. The controller overrides are disabled unless a trial explicitly requests them.

```bash
export PYTHONPATH="$PWD/experiments/iteration2:$PWD/experiments/cuda:$PYTHONPATH"
"$CPY" -m unittest test_control test_perception test_trial test_parity2
"$CPY" experiments/iteration2/run2.py "$run/routes" --workers 8
bash experiments/cuda/build.sh
"$CPY" experiments/cuda/parity2.py "$run/parity2.json"
"$CPY" experiments/cuda/outage.py "$run/outage"
```

The 32 routes used 0a6e279, the short CUDA pairs a6b90db, and the GPS-loss CUDA probe 8eabe6a. The latter overlapped CPU trials. Use these runs for numerical comparison only. The original desktop results are in separate folders named round2-0a6e279, parity2-a6b90db and outage-8eabe6a. Fixed seeds are published development cases.

To audit the published results on the Mac, extract the tarballs in runs/ from the study archive. From the project root use a new output path. The stall check deliberately compares against the original desktop archive exactly. Changing the numerical environment can break that check.

```bash
for name in combined-09f4b7b round2-0a6e279 outage-8eabe6a; do
  tar -xzf "runs/$name.tar.gz" -C runs
done
python experiments/iteration2/check.py runs/round2-0a6e279 runs/combined-09f4b7b build/review
python experiments/iteration2/check_gpu.py runs/outage-8eabe6a
python experiments/iteration2/plot.py runs/round2-0a6e279 runs/outage-8eabe6a build/review/overview.png
```

See [the report](../ITERATION2.md), [control audit](iteration2/CONTROL.md), [perception audit](iteration2/PERCEPTION.md) and [solver diagnostic](cuda/PARITY2.md).

## Bias, steering and slip diagnostics

Use the same pinned WSL environment, REVISION, CPY, PYTHONPATH and fresh run folder as above. The main and supplemental comparisons ran from 4329c10 and 1697982. The fallback replays used 12bd02d. Later code adds diagnostics to the earlier suites. For byte-level provenance use the original revisions. Simulation timing under concurrent workers is not a benchmark.

```bash
export PYTHONPATH="$PWD/experiments/iteration3:$PWD/experiments/iteration2:$PWD/experiments/cuda:$PYTHONPATH"
"$CPY" -m unittest test_run3 test_lateral2 test_lateral test_bias test_trial test_control test_perception test_parity2
"$CPY" experiments/iteration3/run3.py "$run/main" --workers 8
"$CPY" experiments/iteration3/run3.py "$run/extra" --supplement --workers 6
"$CPY" experiments/iteration3/run3.py "$run/fallback" --recheck --workers 2
"$CPY" experiments/iteration3/event.py "$CTRV_RUNS/round2-0a6e279" "$run/event"
```

To rescore the distributed runs, start from the project root. Use the extracted archive or place the downloaded tarballs in runs/. The script requires assertions and compares saved history exactly. A folder containing different runs can fail these checks.

```bash
for name in round2-0a6e279 round3-4329c10 extra-1697982 fallback-12bd02d event-1697982; do
  if [ ! -d "runs/$name" ]; then tar -xzf "runs/$name.tar.gz" -C runs; fi
done
python experiments/iteration3/check3.py runs/round2-0a6e279 runs/round3-4329c10 runs/extra-1697982 runs/fallback-12bd02d build/round3
python experiments/iteration3/plot3.py runs/round2-0a6e279 runs/round3-4329c10 runs/extra-1697982 build/round3/overview.png
```

### Variant key

All arms use the continuous-course round-two startup and restart guard. The baseline `robust` rejects wheel outliers. Archived `guard` uses ordinary fusion. The diagnostic `brake` and `position` branches isolate the demand and planning effects of accepting slip. The `drop` branch skips the five samples entirely. Those three are excluded from policy selection.

- `model` estimates wheel bias without extra speed data. `direct` gives the original estimator a separate noisy speed reading every second. `joint` uses both streams to estimate bias.
- `lateral` uses the first steering trim. `shield` uses nonlinear prediction. Both retain baseline wheel fusion. `combined` and `shield_joint` respectively pair these steering choices with the joint estimator.
- `limited` repeats the two delayed `shield_joint` cases with demand slew limiting only on a solver fallback. It was developed after observing a failure. Report it separately.

The tables identify archived rows and repeat runs. Summary means give equal weight to each route. Reject counts exclude scripted drops. The anchor count is the number of reference readings supplied. Bias diagnostics are blank where no bias is estimated. For delayed offsets the bias RMSE window begins at onset. Along and across errors use the true body axes during the final six seconds of loss for evaluation. No trace-derived truth enters the controller.

[Round-three findings](../ITERATION3.md) · [Observation model](iteration3/BIAS.md) · [Initial steering analysis](iteration3/LATERAL.md)

## Adaptive bias, GPS return and yaw acceleration

Use the pinned CPY and environment from the desktop setup above. The development batch ran at b29f56a. The new-seed batch and reversal replay used 3eeaa74. The detector stress test ran at a4a7bd1. Use a new run directory. Original reports use the named archives so a later rerun does not overwrite historical data.

```bash
export PYTHONPATH="$PWD/experiments/iteration4:$PWD/experiments/iteration3:$PWD/experiments/iteration2:$PWD/experiments/cuda:$PYTHONPATH"
"$CPY" -m unittest test_route test_adaptive test_yaw test_run3 test_lateral2 test_lateral test_bias test_trial test_control test_perception test_parity2
"$CPY" experiments/iteration4/run4.py dev "$run/dev" --workers 8
"$CPY" experiments/iteration4/run4.py fresh "$run/fresh" --workers 8
"$CPY" experiments/iteration4/reversal.py "$CTRV_RUNS" "$run/reversal"
"$CPY" experiments/iteration4/contrast.py "$run/contrast"
```

For the distributed archive, extract the following in the project root. The Mac audit requires NumPy, SciPy and assertions enabled. The figure uses Matplotlib. Use a new build directory for each audit.

```bash
for name in round2-0a6e279 extra-1697982 fallback-12bd02d dev4-b29f56a fresh4-3eeaa74; do
  if [ ! -d "runs/$name" ]; then tar -xzf "runs/$name.tar.gz" -C runs; fi
done
python experiments/iteration4/check4.py runs build/round4
PYTHONPATH="$PWD/experiments/reference" python experiments/iteration4/plot4.py runs build/round4
```

Each row pair identifies an experiment by comparison, case, seed and fault. The development rows reuse archived controls, including the same four clean routes for the preview and alignment comparisons. Count the reused baseline once per contrast. In the fresh rows each route is new.

- `preview` and `settle` add curvature preview and, for the latter, an alignment condition. Both use the prior Shield controller and wheel outlier rejection.
- `yaw` and `yaw_limit` isolate the reversal limiter. Their prior controllers use joint fusion with Shield, respectively without and with fallback limiting.
- `estimate` and `adaptive` add switched bias estimation to the robust wheel estimator, respectively without and with Shield. Both use a separate speed reference at 1 Hz. Switch time is relative to the start of signal loss. The position correction includes the ordinary wheel update on the activation sample.
- In the fresh comparison `baseline` uses robust wheel fusion, Shield and the fallback limiter. `stack` adds adaptive estimation with the independent reference, the yaw limiter and the alignment-based return policy.
- Distances and time are scored separately. The next-40-metre score weights squared cross-track error by travel, splitting the last step at 40 m. Unsettled time counts samples in the first ten seconds from the accepted fix with position or tracking error above 2 m. The earlier stable-time metric instead marks the start of the first qualifying two-second interval.
- The detector-only study uses independent paired errors and no upstream vehicle filter. It does not simulate closed-loop dynamics. Its checks of shifts, slip and late bias are separate from the 56 routes.

[Findings](../ITERATION4.md) · [Adaptive estimator](iteration4/ADAPTIVE.md) · [Yaw model](iteration4/YAW.md)

## Round five · GPS recovery time and route tracking

From the WSL setup at the top of this file, use the pinned Python environment with the original reference and Python paths. The first frozen selection is called `half` in the traces. The gain is 0.040 rad. The previous controllers are `baseline` and `stack` as defined above.

```bash
export PYTHONPATH="$PWD/experiments/iteration5:$PWD/experiments/iteration4:$PWD/experiments/iteration3:$PWD/experiments/iteration2:$PWD/experiments/cuda:$PYTHONPATH"
"$CPY" -m unittest test_guidance test_alignment test_release test_route test_adaptive test_yaw test_run3 test_lateral2 test_lateral test_bias test_trial test_control test_perception test_parity2
for suite in reference pilot gentle fresh replay guard validation prior; do
  "$CPY" experiments/iteration5/run5.py "$suite" "$run/$suite" --workers 8
done
"$CPY" experiments/iteration5/run5.py center "$run/center" --workers 1
```

The recorded runs used snapshots 1c4d302 (fresh references), cae84f3 (speed only and 0.085 rad), da8d543 (0.040 and 0.060 rad), and 167a0f6 (selected setting on new and previous cases). After scoring the first fresh suite, revision 5e02d4a added the guarded setting. The guard and prior suites reuse the two existing sets of cases. Only validation uses new seeds for the guarded setting. A separate single-case centering probe ran at 521370c. Check it against the three recorded guarded batches. See manifests for exact revisions and runtime versions. The pilots use four early returns on the older seeds. They and the complete replay share the same previously archived reference runs. Check the recorded archives without running any simulations as follows, from the extracted project root with NumPy, SciPy and Matplotlib available.

```bash
for name in fresh4-3eeaa74 pilot5-cae84f3 gentle5-da8d543 reference5-1c4d302 fresh5-167a0f6 replay5-167a0f6 guard5-5e02d4a validation5-5e02d4a prior5-5e02d4a center5-521370c; do
  if [ ! -d "runs/$name" ]; then tar -xzf "runs/$name.tar.gz" -C runs; fi
done
python experiments/iteration5/check5.py runs half fresh5-167a0f6 build/round5
python experiments/iteration5/check5.py runs pilot pilot5-cae84f3 build/round5/pilot
python experiments/iteration5/check5.py runs gentle gentle5-da8d543 build/round5/gentle
python experiments/iteration5/check5.py runs replay replay5-167a0f6 build/round5/replay
python experiments/iteration5/check5.py runs guard guard5-5e02d4a build/round5/guard
python experiments/iteration5/check5.py runs validation validation5-5e02d4a build/round5/validation
python experiments/iteration5/check5.py runs prior prior5-5e02d4a build/round5/prior
python experiments/iteration5/center5.py runs center5-521370c build/round5/center
python experiments/iteration5/plot5.py build/round5
python experiments/iteration5/compare5.py build/round5
```

The audit expects new output directories and assertions enabled. For a local rerun, provide the new candidate directory name as the third argument and put its paired reference under the expected archive name in a separate audit root. Keep all historic archives intact.

[Findings](../ITERATION5.md) · [Alignment](iteration5/ALIGNMENT.md) · [Speed release](iteration5/RELEASE.md)

## Round six · Recovering time and testing steering reversals

Use the WSL setup at the top of this guide and a new run directory. The desktop used separate source snapshots, eight workers except for ten on regression, four on bends and two on additional and braking, and the pinned CPU reference. `center` is the previous guarded controller including the round-five restart correction. The `combined` controller is identical between the regression and fresh suites.

```bash
export PYTHONPATH="$PWD/experiments/iteration6:$PWD/experiments/iteration5:$PWD/experiments/iteration4:$PWD/experiments/iteration3:$PWD/experiments/iteration2:$PWD/experiments/cuda:$PYTHONPATH"
"$CPY" -m unittest test_round6 test_pace test_yaw6 test_guidance test_alignment test_release test_route test_adaptive test_yaw test_run3 test_lateral2 test_lateral test_bias test_trial test_control test_perception test_parity2
for suite in reference pilot pace held regression fresh bends additional validation braking confirmation; do
  workers=8
  if [ "$suite" = regression ]; then workers=10; fi
  if [ "$suite" = bends ]; then workers=4; fi
  if [ "$suite" = additional ] || [ "$suite" = braking ]; then workers=2; fi
  "$CPY" experiments/iteration6/run6.py "$suite" "$run/$suite" --workers "$workers"
done
```

The archived versions are 45963ee (new references), a9247b0 (steering and acceleration separately), 6faf5f1 (immediate speed changes), 5b773da (delayed speed changes), 2a08df5 (revised yaw check and historical reruns) and 13becac (fresh comparison). The first two pilots are independent interventions on different cases. The immediate and delayed speed tests also include the first yaw check. Read the original and incident summaries separately. The fresh suite is the first untouched comparison. The bend probe was recorded at 4330a6b and de4ab5f. It is evaluated separately on two more untouched seeds at ca3ca93. The final braking replay and four additional confirmation pairs ran at 933c1fa. The composite check reconstructs the path from the simulation modules and also requires OSQP.

To audit the bundled runs from the extracted root with NumPy, SciPy and Matplotlib, use the following commands with assertions enabled. For new runs, put the reference under the expected directory name in a separate audit root and preserve the archived comparison directories.

```bash
for name in prior5-5e02d4a guard5-5e02d4a validation5-5e02d4a center5-521370c reference6-45963ee pilot6-a9247b0 pace6-6faf5f1 held6-5b773da regression6-2a08df5 fresh6-13becac bends6-4330a6b additional6-de4ab5f validation6-ca3ca93 braking6-933c1fa confirmation6-933c1fa; do
  if [ ! -d "runs/$name" ]; then tar -xzf "runs/$name.tar.gz" -C runs; fi
done
for name in pilot6-a9247b0 pace6-6faf5f1 held6-5b773da regression6-2a08df5 fresh6-13becac bends6-4330a6b additional6-de4ab5f validation6-ca3ca93 braking6-933c1fa confirmation6-933c1fa; do
  python experiments/iteration6/check6.py runs "$name" "build/round6/${name%6-*}"
done
python experiments/iteration6/composite6.py runs build/round6
python experiments/iteration6/plot6.py build/round6
```

[Results](../ITERATION6.md) · [Speed policy](iteration6/PACE.md) · [Yaw protection](iteration6/YAW.md)
