# Review

## 2026-12-19 -- openspec-verify -- dba019a -- no CRITICAL, two warnings

Mode: first (no earlier verify pass).

- Completeness: every task is ticked.
- Correctness: every requirement is covered by a task whose `Test:` exists and passes in the cloud (`bazel test //libs/gpu/... //libs/imgproc:test_derivative`, also with CUDA 12.6 compiled in). The scenario "A device error falls back to the CPU" has no test: no injection seam exists for a failing device.
- Coherence: the code follows the proposal's Decisions. `libs/gpu/README.md`, `libs/gpu/python/README.md`, `docs/BAZEL.md` and `evaluation/performance/README.md` describe the new behavior; the lister names no other stale document.
- Decision log: the change has no `decisions.md`; nothing is open.
- Checks: `openspec validate --strict`, `task-format-check`, lint, format, clang-tidy over the new sources, `typecheck-py` and the doc-comment check pass. Left to CI: the wheel build, `dev-image-check`.

WARNING: `DeviceMatchesCpu` (task 2.1) has not run; its `Deferred:` line names the command for a machine with a CUDA device. The GPU runners (label `ci:gpu`) or Ben's machines discharge it. Name it in the pull request.

WARNING: the scenario "A device error falls back to the CPU" is untested (see Correctness).

## 2026-12-19 -- fresh-context reviewer (task loop) -- 4226a9f..0967fe3 -- the branch

Read the diff against the spec, with extra care for the CUDA path that has only been compiled. No kernel
orientation, rounding, direction-range or OpenCV API-usage bug was found in `gradient_cuda.cpp`. Fixed:

- GPU border handling differs from the CPU's when an image side is at most half the kernel's taps (cudev
  reflects once and takes a modulo): such an image now runs on the CPU, with a test and a spec scenario.
- `SwitchedGradient::process` committed the CUDA choice before the device ran, so a device error left a null
  device behind a CUDA backend: the choice is committed after the device succeeds, and a device error runs the
  image on the CPU with the failure as the reason (spec scenario added).
- `calibrate_gradient` now refuses a device that is not `compatible`, and sizes are checked in 64 bits.
- The README says the magnitude and direction come from the unsaturated filter output and differ from the CPU's
  only where a derivative leaves the `short` range (Sobel of 9 taps or more); the reason for the modulo-2-pi
  tolerance was reworded (there is no `-0` in `short` gradients).

Not fixed, by design: `DeviceMatchesCpu` skips without a device, so the GPU path's equality is unproven until a
GPU runner reports; the Gaussian 31 case is the first to check. The magnitude check cannot see swapped
arguments (L2 is symmetric); `gx`, `gy` and the direction do.
