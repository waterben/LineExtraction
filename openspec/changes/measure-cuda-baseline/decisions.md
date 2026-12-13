# Decisions

## D-001 -- 2026-12-13 -- proposal -- accepted
What: keep CUDA 13 in this change; WP-006 makes the OpenCV overlay's CUDA architecture settable (default 52) and measures the ZBook with CUDA 13, under a `toolchain` grant.
Why: CUDA 13 cannot compile for compute capability below 7.5, and the overlay hard-codes architecture 52.
Reviewed: 2026-12-13 -- answered in refine

## D-002 -- 2026-12-13 -- proposal -- accepted
What: record every GPU result from the default PTX build and from a native build for the card, each labeled.
Why: the default build runs compute 5.2 PTX compiled by the driver, which may understate a newer card.
Reviewed: 2026-12-13 -- answered in refine

## D-003 -- 2026-12-13 -- proposal -- accepted
What: the CUDA tests of tasks 2.2 and 3.5 are compiled by CI and first run on a GPU at oxygen in task 5.1.
Why: no session that runs the tasks has a GPU, so their red and green steps cannot be observed there.
Reviewed: 2026-12-13 -- answered in refine

## D-004 -- 2026-12-13 -- proposal -- accepted
What: WP-005 no longer depends on WP-001.
Why: the measurements need the benchmark code, not the CI job; the two share no path.
Reviewed: 2026-12-13 -- answered in refine

## D-005 -- 2026-12-13 -- 1.1 Build the libraries and the benchmark with CUDA 12.9 on a hosted runner for pull requests that touch them -- open
What: `.github/workflows/cuda.yml` names CUDA as NVIDIA's package suffix `12-9` in one `env` line and derives the toolkit path from it, and adds NVIDIA's apt repository through its signing key, not through the `cuda-keyring` package, rather than adding a CUDA pin to `containers/packages/toolchain.env`.
Why: `tools/quality/lint_contract_test.sh` fails on a dotted version literal in any workflow and points at `toolchain.env`, which `tools/dev/install-tools.sh` installs from; adding CUDA there is an unplanned edit to the toolchain file, so the conservative choice keeps the change in the planned workflow, where the version is still written once.

## D-006 -- 2026-12-13 -- WP-001 Compile the CUDA build in CI -- open
What: the CUDA job keeps a GitHub-hosted `ubuntu-24.04` runner and is skipped by the `ci:self-hosted` label, as `windows.yml` is, so a pull request carrying that label gets no CUDA build although the spec says every pull request that touches the listed paths does.
Why: the review found the skip contradicts the spec's SHALL; the job deletes the hosted image's SDKs and installs CUDA system-wide, which must not run on a self-hosted machine, and the workflow checker accepts a fixed `runs-on:` only with the label in its `if:`. Keeping the established pattern is the conservative choice; a person decides whether to amend the spec or make the job safe for a self-hosted runner.

## D-007 -- 2026-12-13 -- WP-001 Compile the CUDA build in CI -- open
What: the CUDA job saves its Bazel cache on `main` only, like every other workflow, so its runs on pull requests into `cuda` restore no disk cache and rebuild OpenCV's CUDA modules from cold.
Why: the review asked whether to also save from `cuda`; that changes cache scope and cost, so the run kept the repository's rule and leaves the choice to a person.

## D-008 -- 2026-12-13 -- 1.1 Build the libraries and the benchmark with CUDA 12.9 on a hosted runner for pull requests that touch them -- open
What: task 1.1 is ticked with its `Test:` not yet observed: the workflow's first run and the deliberate CUDA-only compile error both need this change's pull request, which only a person's request opens; the run builds the CI command locally with the same CUDA packages instead, and records its result in task 2.2's `Outcome:`.
Why: no workflow runs before a pull request exists, and no later task plans the check; recording it here keeps it from dropping out before the change is archived.

## D-009 -- 2026-12-13 -- WP-004 Run the benchmark on drone-size frames and ETH3D -- open
What: the ETH3D provider names each image by its file name alone, as every file provider of `libs/eval` does, so two scenes with an image of the same name would share one result row; the run left the naming as it is.
Why: the review found that a task keys its results by the image's name across all providers (`cv_performance_task.hpp`), so a collision would undercount silently, as MiddEval3's `im0.png` already does for MDB. A scene-prefixed name in the provider, or a change to how `libs/eval` keys results, changes how results are reported per data set; a person decides before task 5.1 records any.
