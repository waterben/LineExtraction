# Review

## 2026-12-23 -- openspec-verify -- fa46eb2 -- delta pass: no CRITICAL, 0 WARNING, 1 SUGGESTION

Mode `delta` (1 earlier pass, ccdb955). What changed since are the fixes of that pass's findings. Read by the run itself, not by a fresh reviewer.

- `stroke_image` is one function now (`gpu/detail/stroke_image.hpp`), drawn as before: the benchmark finds the same 359 and 2478 segments in it. `CalibrateLsdChains.TheImageHasLinesUnderWeakNoise` holds the noise and the lines, and the spec has a scenario for it.
- `SUGGESTION` D-001 (the name) and D-002 (`imageData()` stays empty) are `defaulted`: no person has reviewed them.

The CPU and the CUDA build and their 19 targets pass in the cloud, the device cases skipped; clang-tidy, format and spelling are clean. The GPU runs at 947c88b are reused: the image has the same pixels and nothing the device runs changed. Left to CI: `make check` as a whole.

## 2026-12-23 -- openspec-verify -- ccdb955 -- first pass: no CRITICAL, 2 WARNING, 3 SUGGESTION

Mode `first` (0 earlier passes), by a fresh-context reviewer, against `origin/cuda` 61e2ed6, which the branch contains.

- `WARNING` `libs/gpu/README.md`: the list of what `le_gpu` exposes left out the detector. Fixed.
- `WARNING` spec, "The calibration command measures the line chain detector": no test held the weak noise, whose lack had moved the crossover from 307200 to 2073600 pixels. Fixed with a test and a scenario.
- `SUGGESTION` `evaluation/performance/README.md`: "equal" was too strong for segments compared within the rounding of the fit. Fixed.
- `SUGGESTION` `libs/gpu/tests/test_lsd_chains.cpp`: only one row with 3 taps was tested as too small. Fixed: 5 taps too, in both directions.
- `SUGGESTION` D-001 and D-002 are `defaulted`.

Checked without a finding: the other requirements and their tests, the hand-resolved merge 7861af5 against both parents, all numbers against the measured values, ADR 0100's Decision, references to plans, tasks and decisions.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 5357b88 -- tasks 1.1, 2.1, 3.1 and the code of 2.2

- `fix` `libs/gpu/python/src/gpu_binding.cpp`: an array refused by `detect` left the lines of the earlier image in the detector. Fixed: they are cleared first, and the Python test holds it.
- `fix` `libs/gpu/python/tests/test_le_gpu.py`: the new tests stood after the block that runs the file as a script. Fixed: it is last again.
- `fix` `libs/gpu/include/gpu/lsd_chains.hpp` and the spec: neither said that an image as small as the kernel's reach runs on the CPU, and no test held it. Fixed in both, with a test.
- `fix` `libs/gpu/include/gpu/lsd_chains.hpp`: the comment on `FT` could be read as a fit in `float`. Fixed: the fitted lines are rounded to `float`.
- `fix` `libs/gpu/tests/test_lsd_chains.cpp`: the case for a refused setting did not look at the lines left. Fixed: it detects first and then expects none.
- `fix` `evaluation/performance/src/lsd.cpp`: the row runs on all cores beside rows on one thread, and its name did not say so. Fixed: `Lsd Chains CPU MT`, explained in the README.
