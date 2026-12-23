# Review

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
