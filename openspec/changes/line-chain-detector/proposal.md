# Proposal

## Why

The line detector that links edge pixels by local rules finds the segments of a
1920x1080 image in 8.5 ms on a GTX 1060, copies included, where `LsdCC` takes
55 ms on that machine's CPU. It is a private prototype so far
(`detail::detect_line_chains`, `detail::DeviceLineChains`): no program can use it
in place of another detector, it does not follow the backend policy, no
calibration measures it, and Python does not see it.

## What Changes

- `lsfm::LsdChains<FT>` (header `gpu/lsd_chains.hpp`, in `lib_gpu`) is a line
  detector on `LsdBase<FT>` with the settings `LsdCC` and the prototype share:
  the two relative thresholds, the fewest pixels of a segment, the error distance
  of the split, and the taps of the Sobel kernel. They have `LsdCC`'s names and
  defaults, also as named values.
- Per image it asks `choose_backend` with the operation `lsd.chains` and the
  number of pixels, and reports which backend ran and why.
- What the detector cannot do, it refuses: images other than `CV_8UC1`, more than
  32767 rows or columns, kernels other than 3 and 5 taps, values out of range.
  What only the device cannot do, a region of a larger image and a device that
  fails, it does on the CPU and says so.
- `lsfm_gpu_calibrate` also times the detector at its image sizes and writes the
  operation `lsd.chains`.
- `le_gpu.LsdChains` is the Python binding, a `le_lsd.LsdBase`.
- A Google Benchmark target times the detector in each mode beside `LsdCC`, and
  the `LSD` test of `eval_performance` gains a row for its CPU form.

Non-goals:

- No gap search and no flags; the backlog holds both.
- No image or segments that stay on the device, and no auxiliary images: the
  derivatives stay on the device and `imageData()` is empty.
- No support pixels of a segment beyond its two ends.
- No profile or preset of the detector in `libs/algorithm`, and no caller of
  `LsdCC` is switched to this class.

## Capabilities

### New Capabilities

- `gpu-line-detector`: the line detector that follows the backend policy, its
  settings, what it refuses, the equality of its two backends, its calibration
  and its Python binding.

### Modified Capabilities

None. The calibration requirements of the other operations stay true; the
command writes one more.

## Impact

- Code: `libs/gpu` (`include/gpu/lsd_chains.hpp`,
  `include/gpu/detail/chain_switch.hpp`, `src/chain_switch.cpp`, tests, a
  benchmark, `calibrate.hpp`, `calibrate.cpp`, `README.md`, `BUILD.bazel`),
  `libs/gpu/python`, `evaluation/performance/src/lsd.cpp`.
- Dependencies: `lib_gpu` depends on `lib_lsd`, headers of this repository's own
  MIT code that bring nothing `lib_gpu` does not link already; `le_gpu` imports
  `le_lsd`. No third-party dependency is added.
- Documents made stale: `libs/gpu/README.md` ("a prototype" and "no class yet"),
  `libs/gpu/python/README.md`, `docs/BAZEL.md` (benchmark table, calibration
  paragraph), `README.md` (module table), `docs/internal/backlog.md` (this item),
  `docs/adr/0100-link-edge-pixels-in-parallel.md` (the link to the description),
  `evaluation/performance/README.md` (the prototype's name, the class's times),
  `evaluation/performance/BUILD.bazel` (a comment).
  Lister terms: `--path libs/gpu --term detect_line_chains --term
  DeviceLineChains --term lsfm_gpu_calibrate --term SwitchedLrDescriptor`.
- CI: `.github/workflows/cuda.yml` compiles the GPU path; the device cases skip
  without a device and run on the owner's GPU machines.

## Sequence

It stands on the faster CPU form and the faster linking on the device, whose
branches it is stacked on. Gap search, flags and segments that stay on the device
come after it.

## Decisions

- The class is a template on the floating-point type, as `LsdBase` is, over one
  class that is not (`detail::ChainSwitch`), which holds the policy, the device
  state and the last result. Both types get the same `float` lines.
- Its name does not start with `Switched`: that prefix marks a class whose CPU
  path is an existing CPU class, and this one's is not `LsdCC`.
- The thresholds are checked together at `detect`, not in the setters, because
  named values are set one at a time and a pair may be out of order in between.
- The error of a refused image or value is `std::invalid_argument`, as in the
  other classes of `lib_gpu`, not `cv::Exception`, as in the detectors of
  `lib_lsd`.
- The calibration times an image of random line strokes under weak noise, not the noise of the
  gradient timers: on noise nearly every pixel is an edge and nearly every chain
  too short, which no camera image looks like.
- The operation has one name for both kernel sizes, since the linking and the
  split, which take most of the time, do not depend on them.
- A failed detection leaves no lines of the image before it.
- Python gets the `float` detector alone; `le_gpu` works in `float` throughout.
- Profile balanced: a library class, a command and Python over kernels that exist.
