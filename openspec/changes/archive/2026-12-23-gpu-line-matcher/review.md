# Review

## 2026-12-23 -- openspec-verify -- bfaad06 -- no CRITICAL, 2 WARNING, 3 SUGGESTION

Mode: `delta` against b364342. Since then `cuda` was merged in (the descriptors of
`LineStream`, and the gap search and corner rule of `LsdChains`), with one conflict in
`libs/gpu/python/README.md`, two `@tparam` comments were added, and the side-by-side timing of
the pair kernels was recorded. No spec this change modifies changed on `cuda`. All tasks are
ticked, the change validates strictly and no decision is open. `bazel test //libs/gpu/...`
passes at this commit without a device; the gate passed at 289affa, before the last merge.

The findings of the earlier section stand: the two WARNINGs, the first as updated there, and
D-001, D-002 and D-003 (`defaulted`) as SUGGESTIONs.

## 2026-12-23 -- openspec-verify -- b364342 -- no CRITICAL, 2 WARNING, 3 SUGGESTION

Mode: `first`. All tasks are ticked, the change validates strictly, no decision is open, and
no `Deferred:` check is left. `bazel test //libs/gpu/...` passes at this commit without a
device; the device cases passed on a GTX 1060 on Linux and Windows at 10cd872, before the
default thresholds changed. The documents the change affects describe the new behavior.
The full gate is left to CI.

- WARNING `libs/gpu/src/pair_kernel.cu`: at 10000 lines per side the line filters took longer
  than an earlier run of the previous kernel. Compared side by side since, at a09767c: the new
  kernel is slower only for the stereo filter at 10000 lines, by about 12 % at the same GPU
  clock, and faster in every other row. The time is the host reading the bits;
  `docs/internal/backlog.md` records it.
- WARNING `evaluation/performance/calibration/oxygen-gtx1060-filters.json`: measured again for
  the new kernel, though no task's `Change:` line names it.
- SUGGESTION D-001, D-002, D-003 (`defaulted`): see `decisions.md`; `openspec-walkthrough`
  reviews them.

## 2026-12-23 -- fresh-context reviewer -- ca8471e.. -- WP-001, WP-002 and WP-003

Read only, against the staged diff; the device path was checked by reading. No `decide`,
no error in the logic of the kernels, the refactoring or the agreement with the CPU matchers.

- `fix` `libs/gpu/tests/test_switched_line_matcher.cpp`: no case went beyond one launch of a kernel. Fixed: one each for the tested pairs, the compared pairs and the described lines.
- `fix` `libs/gpu/tests/test_switched_line_filter.cpp`: the comment gave the old size of a launch. Fixed.
- `fix` `libs/gpu/include/gpu/backend.hpp`, `calibration.hpp`: the sizes of `match.stereo` and `match.motion` were called descriptor pairs. Fixed.
- `fix` `libs/gpu/tests/test_backend.cpp`: the matchers' own thresholds had no case. Fixed.
- `fix` `libs/gpu/src/line_filter.cpp`: the result was copied once per launch. Fixed: it at least doubles its room.
- `fix` `libs/gpu/tests/test_switched_line_matcher.cpp`: no case for sides of a different type and size, nor for a line without a sample. Fixed, on both backends.

## 2026-12-23 -- fresh-context reviewer -- ca8471e.. -- WP-004 and the documents

Read only, against the staged diff. No `decide`, no error in the calibration, the benchmark or the binding.

- `fix` `libs/gpu/README.md`: a crossover measured from images is too low for given descriptors, not too high. Fixed, and `BM_StereoGiven` measures it.
- `fix` `libs/gpu/apps/gpu_calibrate.cpp`: a comment beyond 120 columns. Fixed.
- `fix` `specs/gpu-backend-policy/spec.md`: the requirement on calibrations still named `min_pixels` alone. Fixed with a modified requirement.
- `fix` `libs/gpu/python/tests/test_le_gpu.py`: the wrong type of the right descriptors was hidden by the wrong count on the left. Fixed.
- `fix` `libs/gpu/README.md`, `libs/gpu/python/README.md`: a sample with an undefined image, and the text on `DEFAULT_MIN_PIXELS`. Fixed.
