# Review

## 2026-12-22 -- openspec-verify -- 9e4b9ba -- no critical finding, no warning, eight suggestions

Mode: delta, one earlier pass, at 0c537f7. Compared with `origin/cuda` (7738d2d), which
is merged in. Recommended for verify: opus (claude-opus-5-5, effort medium); this turn
runs claude-opus-5-6.

CRITICAL: none.

WARNING: none.

SUGGESTION

- `openspec/changes/cuda-python-wheel/proposal.md:75`: it now gives cuBLAS, cuFFT and
  NPP 1.2 GB. The three are 1,015 MiB on PyPI, about 1.1 GB; 1.2 GB is everything an
  install downloads, as `decisions.md` and `docs/BAZEL.md` say.
- `docs/internal/backlog.md:206`: cuBLAS alone is 554 of the 1,157 MiB, a little less
  than half. It is more than half only with nvrtc (85 MiB), which nothing else
  requires. Say "with the nvrtc package it brings".
- `tools/release/wheel_smoke.py:51`: the filter is compared by its even response only.
  A wrong `odd_x` or `odd_y` on the device would pass, while the spec says that the
  filter matches.
- `tools/release/wheel_check.py:108`: for the CPU wheel, nothing reads the modules'
  run path, though the requirement says that the library search path stays unchanged.
  The first pass read it by hand and found none.
- `.github/workflows/release.yml:8`: the header names only the CUDA wheel's check, and
  `docs/development/release.md:54` leaves the CPU wheel's out of the numbered steps.
  The release now runs both.
- D-001, `defaulted`: NVIDIA's packages are required, not bundled.
  `openspec-walkthrough` can review it.
- D-002, `defaulted`: both wheels are the distribution `lsfm`.
  `openspec-walkthrough` can review it.
- D-003, `defaulted`: the wheel requires cuBLAS. `openspec-walkthrough` can review it.

The first pass's findings, checked again

- Dropped, the CRITICAL: task 2.3 is ticked. Its outcome records a run on a GTX 1060
  without a toolkit, where the gradient and the filter ran on the device and matched
  the CPU. That covers the scenario "A machine with a CUDA device". This pass could not
  repeat it.
- Dropped, all four WARNINGs: `docs/LICENSES.md` lists nvrtc; the release checks the CPU
  wheel before it publishes; every path the change touches is on a `Change:` line; the
  `cuda-wheel` job selects `--config=ci`.
- Dropped, the first six SUGGESTIONs: which wheel pip prefers, a filter on the device,
  the finding for a fallback to the CPU, the header of `build.sh`, "self-contained", and
  the count of 16 libraries. The three `defaulted` decisions stand, above.

Checked in this pass

- `wheel_check --cuda 12.6` on the CUDA wheel built from the merged tree
  (`/tmp/rel-merged`): no finding, eight modules, 16 NVIDIA libraries, all from the
  environment. Without `--cuda` it gives five findings on that wheel, and none on the
  CPU wheel built before the merge. The release's pattern for the CPU wheel's file name
  does not match the CUDA wheel's.
- The tests under `tools/release` (30 passed, 17 of them in `test_wheel_check.py`),
  `ruff` and `mypy` on it, `lint-shell`, `lint-actions`, `lint-spell`, `license-check`,
  `lint_contract_test.sh`, `openspec validate --strict`, `task-format-check` and the
  decision log: all pass.
- Each document the lister shows as unchanged is still accurate.

Not checked

- The merged tree on a GPU. Task 2.3's wheel is from dec25de; since then the merge
  changed the edge linking on the device and added line graph matching to `le_lfd`,
  and nothing in the gradient or the filter.
- A CPU wheel of the merged tree. `make check` and `make core-build`, which
  `.agents/project.toml` asks for on `python/BUILD.bazel`, were not run; the pull
  request's gate must.
- `tools/dev/install-cuda.sh`, and both workflows: `cuda.yml` runs on the pull request,
  `release.yml` only in a release. Disk and time on a hosted runner.

## 2026-12-22 -- openspec-verify -- 0c537f7 -- one open task, four warnings, no defect in the wheel

Mode: first, no earlier pass. Compared with `origin/cuda`. Recommended for verify:
opus (claude-opus-5-5, effort medium); this turn runs claude-opus-5-6.

CRITICAL

- `tasks.md:41`: task 2.3, the run on a GTX 1060, is not ticked. This is known and
  under way on another machine. Until it passes, nothing proves the scenario "A
  machine with a CUDA device", and the change cannot be archived.

WARNING

- `docs/LICENSES.md:86`: the table of NVIDIA packages leaves out
  `nvidia-cuda-nvrtc-cu12`. `nvidia-cublas-cu12` 12.9.3.13 requires it, and pip
  installs it with the wheel. It is NVIDIA proprietary like the others. The table
  does list `nvidia-nvjitlink-cu12`, which comes in the same way.
- `specs/python-cuda-wheel/spec.md:17`: no repeatable check covers the scenario "A
  build without CUDA". The recorded run is right: I read the built wheel again, and
  it has no local version, requires `numpy` alone and has no run path. But nothing in
  the gate or in `release.yml` would notice a CPU wheel that required NVIDIA's
  packages.
- `tasks.md`: the branch changes `containers/packages/toolchain.env` (a comment) and
  `docs/internal/backlog.md`, and no task's `Change:` line names them. That is a
  cause for `make check`, which was not run here; the pull request's gate must.
- `.github/workflows/release.yml:79`: the `cuda-wheel` job does not select
  `--config=ci`, as `cuda.yml` and the setup action do. So it runs without
  `--lockfile_mode=error`, and Bazel may resolve a stale lock anew instead of
  failing, for a wheel that ships.

SUGGESTION

- `docs/BAZEL.md:742`: `2026.1.5.1+cu126` sorts above `2026.1.5.1` and also satisfies
  `==2026.1.5.1`. Where pip sees both wheels, as with `--find-links` on a release's
  files, it takes the CUDA one. Say so, and to install by file name.
- `tools/release/wheel_smoke.py:36`: with a device, only Sobel runs. cuFFT is loaded
  but never called there. One frequency operator in task 2.3's run would show that it
  works from NVIDIA's packages.
- `tools/release/wheel_check.py:103`: if the policy `cuda` falls back to the CPU, the
  finding says that the gradient differs, which is not what happened.
- `tools/release/build.sh:22`: the header says the workflow builds and pushes
  production images. This branch removed that claim from `release.yml`, which pushes
  none.
- `docs/BAZEL.md:709`: the text still calls the wheel self-contained and fit for any
  Linux x86_64 machine; the list below it names glibc 2.38 and ARPACK.
- `tasks.md:18`: the outcome says 17 NVIDIA libraries. The check lists 16, for this
  wheel and for the release one.
- D-001, `defaulted`: NVIDIA's packages are required, not bundled.
  `openspec-walkthrough` can review it.
- D-002, `defaulted`: both wheels are the distribution `lsfm`.
  `openspec-walkthrough` can review it.
- D-003, `defaulted`: the wheel requires cuBLAS. `openspec-walkthrough` can review it.

Checked in this pass

- Every other scenario, read against the code. The proposal's Decisions are followed.
  The release job needs the `cuda-wheel` job, so a failed check stops it before the
  tag.
- `wheel_check` on the built release wheel: no finding. It gives five findings on the
  CUDA wheel from before the change and on the CPU wheel, and one with
  `--require-device`, since this machine has no GPU.
- `openspec validate --strict`, `task-format-check`, the decision log, the other
  contract checks of the `test` step that need no build, `format-check-py`, and the
  tests under `tools/release`, `tools/ci`, `tools/dev`, `tools/planning` and
  `tools/quality` (880 passed, 8 skipped).
- Each document the lister shows as unchanged is still accurate.
  `docs/BAZEL.md:761` links to a spec that exists only once the change is archived.
- `origin/cuda` is one pull request (#81) ahead. It merges without a conflict; the
  merged tree was not built.

Left to CI or not checked: `make check` and `make core-build`, which
`.agents/project.toml` asks for on `python/BUILD.bazel`; `tools/dev/install-cuda.sh`;
both workflows, `release.yml` only by a release; disk and time on a hosted runner; a
machine that has no toolkit installed at all.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 1f171d7.. -- WP-001 and WP-002, without task 2.3

One review over both work packages, since the second was written while the first
compiled. Eight findings; all `fix` findings are fixed in the reviewed commit.

- `fix`, high: the check passed a wheel whose `le_lfd` needs the system's ARPACK,
  which the build machine has and a user's may not. The check now reports every
  library a module needs that is neither NVIDIA's nor on a short list, and the
  documents name ARPACK. Bundling it is in the backlog.
- `fix`, medium: NVIDIA libraries the pattern did not name, such as cuSPARSE, would
  have passed. The pattern names them; the spec no longer claims that the runner's
  search path lacks the toolkit.
- `fix`, medium: the CPU half of a release did not turn CUDA off, so a machine with
  a detected toolkit would have built the CUDA wheel twice. It does now.
- `fix`, low: an empty directory of prebuilt wheels was accepted. It is an error.
- `fix`, low: a comment of `cuda.yml` called its wheel the one a release ships; the
  release builds it optimized.
- `fix`, low: `toolchain.env` named one workflow that installs the toolkit.
- `fix`, low: `release.yml` ran a pipe without `pipefail`.
- `decide`, low: the CPU wheel is built without optimization. It was so before this
  change and stays so; the backlog has it, with a measurement.

Not confirmed by reading: that the CPU wheel builds on a machine without a toolkit,
which the pull request's gate shows, and that a hosted runner has the disk and time
for the optimized CUDA build.
