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
