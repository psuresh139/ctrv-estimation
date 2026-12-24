# Seed 702 feedback diagnostic

The existing symmetric-root experiment still had command discrepancies on seed
702. One hypothesis is that last-bit differences in confidence margins change
the solver trajectory. Test that by capturing raw soft bounds and the values
passed to OSQP, then repeating with a small, common input perturbation.

Run from the repository root in the desktop environment used for sensitivity.py.
Supply CPY, REVISION and a fresh destination via OUT.

```sh
export PYTHONPATH="$PWD/experiments/reference:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$PWD/build:${LD_LIBRARY_PATH:-}"
export OMP_DYNAMIC=false OMP_WAIT_POLICY=PASSIVE
export REVISION
experiments/cuda/build.sh
"$CPY" experiments/cuda/test_parity2.py -v
"$CPY" -u experiments/cuda/parity2.py "$OUT/parity2.json"
```

The first record compares Python and CUDA horizon moments under the symmetric
root for seed 702. The next four pairs use the symmetric root and adjusted
bounds on seeds 701 through 704. Each run lasts 60 steps. Only the horizon
moment call uses CUDA. Both estimators run in Python.

The candidate replaces each dimensionless soft upper bound u by the smaller
of u and (round_to_even(u / h) − 0.5) h, where h = 1e−9. It moves either side
of each soft interval inward by at most h in exact arithmetic. Dynamics, hard
command limits, slack positivity, solution tolerances and outputs are untouched.
The half-grid offset keeps zero away from rounding boundaries. Nearby values
can still land in different cells. The probe assumes the current N=20 row layout.

For seed 702 inspect the per-step maxima in zero-based order. Compare raw_soft
to effective_u, then inspect Ax, q, lower, warm_x, iteration counts (CPU, GPU)
and command differences. Once commands diverge the two runs see different
states. Later discrepancies cannot isolate the first cause.

The feedback check retains both absolute and relative tolerances of 1e−5
against paired CPU arrays. Gate and fallback decisions must agree. The candidate
also requires zero fallbacks on both sides. A failed candidate writes JSON then
exits nonzero. Inspect cpu_vs_unrounded_symmetric_cpu separately for the policy
effect on seed 702. Even a passing pair can move both controllers away from
the previous policy. This development experiment does not qualify a replacement
for the original Python reference or measure speed.
