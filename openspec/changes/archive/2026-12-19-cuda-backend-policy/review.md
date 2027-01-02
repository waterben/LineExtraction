# Review

## 2026-12-19 -- openspec-verify -- 11a952b -- no findings, ready to archive

Mode: first (no earlier verify pass).

- Completeness: every task in `tasks.md` is ticked.
- Correctness: every requirement is covered by a task whose `Test:` exists; the package tests passed in the cloud and on the pull request's `gate` job at 6ea3236 (merged into `cuda`).
- Coherence: the code follows the proposal's Decisions. The affected documents (`README.md`, `docs/BAZEL.md`, `libs/gpu/README.md`, `libs/gpu/python/README.md`) were written in this change and describe the new behavior; `lint_contract_test.sh` checks the documented defaults against the headers. The lister, run against `origin/cuda`, reads them as unchanged only because the pull request has merged there.
- Decision log: `decisions.md` checks clean; D-001 to D-003 are `accepted`, nothing `open` or `parked`.
- Checks: `openspec validate cuda-backend-policy --strict` and `task-format-check` pass. Left to CI: the wheel build, `dev-image-check`, and every GPU case (no GPU in the cloud).

## 2026-12-19 -- fresh-context reviewer (task loop) -- 9bfa594.. -- the branch

The three work packages were implemented in one pass and reviewed once over the branch, the `batch` shape, because their files grew together (the choice, the calibration and the Python module share two headers).

Findings and what was done:

1. `decide` -- a bad calibration file stops `choose_backend` even in mode `cuda`, which never uses it. Fixed for mode `cuda` (no file is read there); the rest is D-002 in `decisions.md`.
2. `fix` -- `docs/BAZEL.md` said the variables set the policy of a program that sets none; only `from_environment()` reads them. Reworded in `docs/BAZEL.md`, `libs/gpu/README.md` and the proposal.
3. `fix` -- `libs/gpu/README.md` links `openspec/specs/gpu-backend-policy/spec.md`, which exists once the change is archived; archiving is planned before the branch merges, so the link stays.
4. `fix` -- members without a default member initializer (`CudaDevice::name`, `Workload::operation`, `BackendChoice::reason`, `CalibrationEntry::samples`, `Calibration::device_`, `Calibration::entries_`). Initialized with `{}`.
5. `fix` -- `find_crossover` depended on the order of equal-size samples. Two samples of one size are now refused, with a test.
6. `fix` -- `from_json` accepted a negative size, an out-of-range capability number and a non-positive time. Each is now an error, with tests.
7. `fix` -- `cuda_device.cpp` lacked `<algorithm>` and `<cstdint>`. Added.
8. `decide` -- empty policy variables are errors, empty path variables count as unset: D-001.
9. `decide` -- the per-user path order on Windows under Git Bash, and a non-atomic `save`: D-003.
10. `fix` -- the doc of `load_active_calibration` implied a warning on a machine without a device. Reworded.
11. Informational: `BackendContext::detect` is tested only without a device, and Python has no `to_json` or warn-once test. Left; the device cases need a GPU, which this session lacks.

## 2026-12-19 -- Codex review of the pull request -- 75be943..

- `fix` (P2) -- `from_json` accepted a stored crossover that its samples do not give, and empty or repeated-size sample sets. It now runs the samples through `find_crossover` and refuses a mismatch, with tests.
- `fix` (P1) -- the documented default threshold and win margin had no check against `kDefaultMinPixels` and `kGpuWinMargin`. `tools/quality/lint_contract_test.sh` now reads both constants and fails when `libs/gpu/README.md` or `libs/gpu/python/README.md` states another value.
