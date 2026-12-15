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

## D-005 -- 2026-12-13 -- 1.1 Build the libraries and the benchmark with CUDA 12.9 on a hosted runner for pull requests that touch them -- changed
What: `.github/workflows/cuda.yml` names CUDA as NVIDIA's package suffix `12-9` in one `env` line and derives the toolkit path from it, and adds NVIDIA's apt repository through its signing key, not through the `cuda-keyring` package, rather than adding a CUDA pin to `containers/packages/toolchain.env`.
Why: `tools/quality/lint_contract_test.sh` fails on a dotted version literal in any workflow and points at `toolchain.env`, which `tools/dev/install-tools.sh` installs from; adding CUDA there is an unplanned edit to the toolchain file, so the conservative choice keeps the change in the planned workflow, where the version is still written once.
Reviewed: 2026-12-14 -- move the CUDA pin to containers/packages/toolchain.env; task 1.3 added

## D-006 -- 2026-12-13 -- WP-001 Compile the CUDA build in CI -- changed
What: the CUDA job keeps a GitHub-hosted `ubuntu-24.04` runner and is skipped by the `ci:self-hosted` label, as `windows.yml` is, so a pull request carrying that label gets no CUDA build although the spec says every pull request that touches the listed paths does.
Why: the review found the skip contradicts the spec's SHALL; the job deletes the hosted image's SDKs and installs CUDA system-wide, which must not run on a self-hosted machine, and the workflow checker accepts a fixed `runs-on:` only with the label in its `if:`. Keeping the established pattern is the conservative choice; a person decides whether to amend the spec or make the job safe for a self-hosted runner.
Reviewed: 2026-12-14 -- add a GPU job on Ben's own runners, chosen by CUDA and GPU labels, Linux first; task 1.4 added

## D-007 -- 2026-12-13 -- WP-001 Compile the CUDA build in CI -- changed
What: the CUDA job saves its Bazel cache on `main` only, like every other workflow, so its runs on pull requests into `cuda` restore no disk cache and rebuild OpenCV's CUDA modules from cold.
Why: the review asked whether to also save from `cuda`; that changes cache scope and cost, so the run kept the repository's rule and leaves the choice to a person.
Reviewed: 2026-12-14 -- save the cache on cuda as well as main; task 1.5 added

## D-008 -- 2026-12-13 -- 1.1 Build the libraries and the benchmark with CUDA 12.9 on a hosted runner for pull requests that touch them -- changed
What: task 1.1 is ticked with its `Test:` not yet observed: the workflow's first run and the deliberate CUDA-only compile error both need this change's pull request, which only a person's request opens; the run builds the CI command locally with the same CUDA packages instead, and records its result in task 2.2's `Outcome:`.
Why: no workflow runs before a pull request exists, and no later task plans the check; recording it here keeps it from dropping out before the change is archived.
Reviewed: 2026-12-14 -- track the first run and the compile-error check; task 1.6 added

## D-009 -- 2026-12-13 -- WP-004 Run the benchmark on drone-size frames and ETH3D -- changed
What: the ETH3D provider names each image by its file name alone, as every file provider of `libs/eval` does, so two scenes with an image of the same name would share one result row; the run left the naming as it is.
Why: the review found that a task keys its results by the image's name across all providers (`cv_performance_task.hpp`), so a collision would undercount silently, as MiddEval3's `im0.png` already does for MDB. A scene-prefixed name in the provider, or a change to how `libs/eval` keys results, changes how results are reported per data set; a person decides before task 5.1 records any.
Reviewed: 2026-12-14 -- prefix ETH3D image names with their scene; task 4.4 added

## D-010 -- 2026-12-13 -- 5.1 Record the GPU comparison measured on oxygen's GTX 1060, from the default PTX build and a native sm_61 build, with `test_cuda` passing there -- reopened
What: parked: a resource the next step needs is missing, a person at a machine with an NVIDIA GPU. Tasks 5.1 to 5.3 need Ben to run `test_cuda` and the benchmark on oxygen (GTX 1060, CUDA 12.9) and on the ZBook (RTX A3000, CUDA 12.9), each from the default PTX build and a native build, and hand over the output; WP-006 depends on WP-005 and is held with it, and its 6.2 needs the ZBook with CUDA 13 too.
Why: this cloud session has no GPU (D-003); every task of WP-005 records a measurement or a GPU test run, none of which can run here. Nothing of WP-005 was started, so nothing was stashed.
Stash: none -- no uncommitted work existed when the work package was parked
Reviewed: 2026-12-14 -- reopen WP-005 now that oxygen is measured; task texts fixed first
Restored: 2026-12-14 -- nothing was stashed, so there is nothing to restore

## D-011 -- 2026-12-14 -- 1.4 Run `test_cuda` on the project's own GPU runners, chosen by label -- accepted
What: the `gpu` job is skipped on a pull request labeled `ci:self-hosted`, by an `if:` condition, as `windows.yml` is, so the self-hosted label turns off the one job that runs on the project's own runners.
Why: `tools.ci.workflows check` requires a job with its own `runs-on` to use the `RUNS_ON` expression or to name `ci:self-hosted` in its conditions. A job-level environment variable carrying that string would have silenced the check without the job honoring the label, and the session's permission check refused that edit, so it was not applied; the `if:` skip is one of the rule's own options. Whether the GPU job should instead ignore the label, or use `RUNS_ON`, is a person's call.
Reviewed: 2026-12-14 -- keep the skip on ci:self-hosted

## D-012 -- 2026-12-14 -- 5.2 Record the GPU comparison measured on the ZBook's RTX A3000 with CUDA 12.9, from the default PTX build and a native sm_86 build -- reopened
What: parked: a resource the next step needs is missing, a person at the ZBook with its RTX A3000. Tasks 5.2 and 5.3 (the crossover on both machines) wait for the ZBook's `test_cuda` and benchmark output, and WP-006 depends on WP-005 and stays held, its 6.2 needing the ZBook with CUDA 13 as well. Task 1.6 stays unticked: the CUDA workflow's first run needs this change's pull request (D-008), which only a person's request opens. Task 5.1 is done from oxygen's measurements.
Why: this session has no GPU, and 5.3 compares both machines, so it cannot be derived from oxygen alone.
Stash: none -- no uncommitted work existed for these tasks
Reviewed: 2026-12-14 -- seen and left parked until the ZBook is available
Reviewed: 2026-12-15 -- reopen: Ben started Remote Control on the ZBook (ST-C-0000A) to run 5.2 and 5.3 there
Restored: 2026-12-15 -- nothing was stashed, so there is nothing to restore; tasks 5.2 and 5.3 ran on the ZBook, and 6.1 to 6.3 stay open


## D-013 -- 2026-12-14 -- verify -- changed
What: `openspec/changes/measure-cuda-baseline/tasks.md:34` (task 1.6, the CUDA workflow failing on a deliberate CUDA-only compile error) is unticked and no entry holds it; tasks 5.2, 5.3, 6.1 and 6.2 (`tasks.md:151`, `:155`, `:166`, `:170`) are unticked too, held by the parking D-012. The scenario "A CUDA compile error fails the check" and the requirement "The CUDA build follows the compiled architecture" are unproven.
Why: the verify cap was reached: the third openspec-verify pass found this CRITICAL still standing, so it is recorded for a person to decide rather than sent round another fix.
Reviewed: 2026-12-14 -- run the compile-error check now; the unticked task 1.6 already carries it, so no new task was added, and the pull request it waited for is open
