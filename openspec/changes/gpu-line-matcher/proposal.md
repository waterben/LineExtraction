# Proposal

## Why

`StereoLineMatcher` and `MotionLineMatcher` of `lib_lfd` run four stages: choose the
candidate pairs, describe the lines, compare the descriptors of each pair, and keep a
pair whose two lines are each other's best. The first two have a GPU path, each with its
own copies to and from the device; the comparison and the check have none.

The line filters also start late on the GPU: on a GTX 1060 from about 1000 (motion) and
4000 lines per side (stereo), while mode `auto` without a calibration sends them there
from 278. One thread tests a first line against every second one, twice, so few lines
leave most of the card idle.

## What Changes

- `lsfm::SwitchedStereoLineMatcher` and `lsfm::SwitchedMotionLineMatcher` (header
  `gpu/line_matcher.hpp`, in `lib_gpu`) give the matches of two sets of lines with all
  four stages on the CPU or on a CUDA device. They take the gradients and the image of
  both sides, or the descriptors of both.
- On the device the pairs, the descriptors and the distances stay there. Only the best
  partner of each line of both sides is downloaded, and the host joins the two lists.
- The device tests of the line filters are split among threads over both sets and run
  once instead of twice.
- An operation can have a default threshold of its own, `default_min_pixels(operation)`,
  which holds until a calibration or a changed `min_pixels` replaces it. The line filters
  and the matchers have one.
- `lsfm_gpu_calibrate`, a Google Benchmark target and `le_gpu` cover the two matchers.

Non-goals:

- No `k` and no `radius`, which the CPU matchers' constructors hand to `FmBruteForce`;
  both are off there by default.
- No device path for images or lines that already live on the device.
- No change to the rules of the CPU filters and matchers.

## Capabilities

### New Capabilities

- `gpu-line-matcher`: the matches of the stereo and of the motion line matcher that follow
  the backend policy, their agreement with the CPU matchers and between the backends, and
  their calibration.

### Modified Capabilities

- `gpu-backend-policy`: an operation can have a default threshold of its own.
- `gpu-line-filters`: the threshold without a calibration.

## Impact

- Code: `libs/gpu` (a header, sources, two kernels, tests, a benchmark, the calibration),
  `libs/gpu/python`, an accessor in `libs/lfd/include/lfd/detail/grad_img_rows.hpp`, and
  the target `//libs/lfd:lib_lfd_matchers` of the two CPU matchers alone, which the tests
  and the benchmark compare with.
- API: two classes and the function `default_min_pixels` are new. Mode `auto` keeps small
  calls of the line filters on the CPU.
- Dependencies: none.
- Documents made stale: `libs/gpu/README.md`, `libs/gpu/python/README.md`,
  `docs/BAZEL.md`, `README.md` (the module table), `libs/lfd/README.md`,
  `evaluation/performance/README.md`, `docs/internal/backlog.md`.
  Lister terms: `--path libs/gpu --path libs/lfd/include/lfd/detail/grad_img_rows.hpp
  --term StereoLineMatcher --term MotionLineMatcher --term SwitchedStereoLineFilter
  --term min_pixels --term lsfm_gpu_calibrate`.
- CI: the CUDA workflow compiles the device path. Its cases skip without a device and are
  run by hand on a GTX 1060, on Linux and on Windows.

## Decisions

- The distance of two descriptors is computed by one function that both backends compile,
  not by `cv::norm`: OpenCV picks its code by the processor, so its last bit is not the
  same on every machine. The sums are in `double` of differences in `float`, whose squares
  are exact there, so a fused multiplication changes nothing.
- Of candidates at the same distance the one with the smallest index is the best.
  `std::sort` leaves the CPU matchers' choice open.
- The best partner of a line is the minimum of a 64-bit number, the distance's bits above
  the partner's index, so one atomic operation settles both and the order of the threads
  does not matter.
- The device writes the kept pairs to a list in any order, and compares only those: a
  `double` operation is slow on a consumer card, and in the test of all pairs it would
  hold up the threads that have none. A list that turns out too short is made as long as
  needed and written again.
- The filters return one bit per pair, 64 per thread, and the host reads the pairs from
  the bits. This needs one pass, no count and no order to restore.
- The mean distance the motion matcher uses as its limit is a `float` sum in the order of
  the lines, so the host computes it.
- The default thresholds are a table of operation names beside `choose_backend`, so C++,
  Python and a calibration ask by the same name and no caller has to pass a number.
- `min_pixels` counts as changed when it is not `kDefaultMinPixels`. A caller who wants
  exactly 76800 for the line filters has to calibrate; making the field optional would
  change the type that Python and the environment set.
- Profile balanced: a kernel, library classes, a command and Python.
