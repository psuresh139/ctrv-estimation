# Mac → ComputeLab

Use the Mac as the main editing checkout. The desktop holds a private Git remote and a separate Linux checkout. Windows SSH uses the existing `computelab` Tailscale address. Each Git connection runs its Git service inside Ubuntu-24.04. The machines can exchange commits without publishing the project or copying SSH keys.

## Routine on the Mac

Open Terminal in this folder. Codex can run the same commands. Keep Tailscale connected and the desktop awake for remote work. Local commits work offline.

```sh
./desktop status
git status --short
git diff
# Stage the intended files, for example
git add src/filter.cpp
git diff --cached
git commit -m "Describe the change"
./desktop sync
```

Skip the example edit and commit if your work is already committed. Sync pushes clean local main, fast-forwards the WSL checkout to the same commit, rebuilds Linux C++, checks CUDA with a four-element tensor and runs the native and Python smoke tests. It prints a unique check folder. The build and tests cover the CPU implementation. The experimental CUDA predictor has a [separate benchmark](experiments/README.md).

- `./desktop status` shows the Mac commit, the actual remote main ref, the WSL checkout, GPU and CUDA availability. The local branch status can be stale until a fetch.
- `./desktop verify` repeats checks without pushing. A failed build leaves the pushed commit and log in place. Fix forward and sync again.
- `./desktop shell` opens an interactive WSL session in the working tree with the compute environment selected.
- `./desktop get RUN_NAME` copies one desktop run into ignored `runs/RUN_NAME.tar.gz` on the Mac. It checks the archive and refuses an existing destination. Use the printed folder name, for example a `check-...` name. Inspect with `tar -tzf runs/RUN_NAME.tar.gz`. Ordinary source sync does not transfer new run directories.

## Where files live

| Purpose | Path |
|---|---|
| Mac source and private Git history | This folder, `ctrv_lab` |
| Desktop bare repository | `/home/sures/computelab/ctrv-lab/repo.git` |
| Desktop Codex working directory | `/home/sures/computelab/ctrv-lab/src` |
| Output storage | `/home/sures/computelab/ctrv-lab/runs` |
| Project-local Eigen headers | `/home/sures/computelab/ctrv-lab/deps/eigen/usr/include/eigen3` |
| Desktop Python | `/home/sures/computelab/envs/gpu/bin/python` |

For a Codex session on the desktop, open the **src** directory in WSL and run `source tools/wsl-env.sh` in Bash. The script sets `$PY`, `$CTRV_RUNS`, CUDA paths, single-threaded BLAS and Eigen for this shell only. Use a fresh run subdirectory per experiment and record the Git commit and environment. Do not update the checkout mid-run. The shared GPU environment has different NumPy and SciPy versions from the Mac. For a controlled comparison use a separate pinned environment and record the toolchain on each machine. The original checkout and notebooks stay on the Mac. A pinned copy of the Python simulator now lives under `experiments/reference`.

## If you edit on the desktop

Prefer a named branch. In WSL create it with `git switch -c desktop/my-change`, commit selected files, run `git push -u origin HEAD`, then return to a clean `main` with `git switch main`. Git may require your user identity for the first desktop commit. On the Mac use `git fetch desktop`, inspect `git diff main...desktop/desktop/my-change`, then integrate the change deliberately. A fast-forward is possible with `git merge --ff-only desktop/desktop/my-change` when histories permit. Run `./desktop sync` after integration.

If desktop main already advanced, fetch, review and use `git pull --ff-only desktop main` on the Mac when possible. Sync stops on unpublished desktop commits, an off-main branch, visible local edits or diverged history. There is no automatic reset, force push or deletion. A plain `git push` updates the bare remote only. Use the sync helper to update the working tree.

## Recovery

The private remote is a second copy of committed files, not an independent off-site backup. The original GitHub repository is separate. From another Mac directory with the same SSH alias, recover the history with

```sh
git clone --origin desktop --upload-pack='wsl.exe -d Ubuntu-24.04 git-upload-pack' \
  computelab:/home/sures/computelab/ctrv-lab/repo.git ctrv_lab
cd ctrv_lab
./desktop configure
./desktop status
```

The portable ZIP is a source snapshot and omits Git metadata. Use the clone command to resume the same history. If the desktop is unreachable, first check `ssh computelab hostname` and the Tailscale connection. Keep host verification enabled. This setup needs no inbound public port or new Windows service.
