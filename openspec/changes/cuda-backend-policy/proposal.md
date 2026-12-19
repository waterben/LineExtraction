# Proposal

## Why

CUDA is a build-time switch that only the benchmark uses: nothing in `libs/`
chooses the GPU, and a CUDA build runs the same CPU code as any other. The
measurements of the GPU benchmark show why a fixed choice is wrong. With the
copy to the GPU counted, a 3x3 convolution and the Sobel gradient are faster on
all CPU cores at 1920x1080 on both measured cards, and the two tie at
3840x2160, while the 7x7 and larger convolutions and the FFT are faster on the
GPU from 0.15 MP (oxygen) or 1080p up. Between 0.15 MP and 2.1 MP, where most
of the data sets lie, the crossover has not been measured. A library that is
to use the GPU only where it pays needs one place that decides, a way to
override that decision, and a way to replace its default with the machine's
own measurement.

This change builds that place and nothing that uses it yet. The GPU gradient
that does use it, and the command that measures the crossover, follow in the
next change on the `cuda` branch (see Sequence).

## What Changes

- A new package `libs/gpu` (`lib_gpu`, namespace `lsfm`) holds the runtime
  backend switch. Its public headers name no CUDA type, and it builds and runs
  in a build without CUDA, where the GPU is never available.
- `BackendPolicy` has a mode (`auto`, `cpu` or `cuda`), `min_pixels` (the image
  size below which `auto` stays on the CPU) and the CUDA device index. A
  policy comes from the program, or from the environment variables
  `LSFM_BACKEND`, `LSFM_MIN_PIXELS` and `LSFM_CUDA_DEVICE`, which
  `BackendPolicy::from_environment()` reads; a program that builds its own
  policy does not read them, and an unset variable keeps the default.
- `choose_backend` decides CPU or CUDA for one piece of work, described by its
  operation name, its pixel count and whether its input already lives on the
  GPU, and says why. `cpu` always picks the CPU. `cuda` picks CUDA, and falls
  back to the CPU with a warning, printed once, when the build or the machine
  has no usable device. `auto` picks CUDA only when a device is usable and
  either the input is already on it or the pixel count reaches the threshold.
- The threshold of `auto` is, in order, the calibrated crossover of that
  operation on this device, else the policy's `min_pixels`. The default
  `min_pixels` is 4 000 000, between the 1080p frame, where the CPU beat the
  GPU with its copy on both cards, and the 4K frame, where they tied; it holds
  until a calibration replaces it.
- A `Calibration` records, per operation, timed samples (pixel count, CPU
  milliseconds, GPU milliseconds) and the crossover found in them, for one named
  device. It is written to and read from a JSON file, found through
  `LSFM_CALIBRATION` or a per-user default path, and ignored, with a warning
  printed once, when it was measured on another device.
- `le_gpu`, a Python module of the `lsfm` wheel, exposes the policy, the choice,
  `cuda_available()` and the calibration, so a Python user sets the same
  switch as a C++ one.

Non-goals:

- No GPU code: no kernel, no `cv::cuda` call except counting the devices and
  reading the name of one. The GPU gradient comes in the next change.
- No calibration command and no timing code. This change only holds and applies
  what a calibration records.
- No change to any detector, edge source or existing library behavior.
- No CUDA wheel and no change to the release workflow; `le_gpu` is part of the
  CPU wheel, where the GPU is never available.
- No multi-GPU scheduling. `device` names the one device a caller uses.

## Sequence

M1 of the CUDA plan is cut into three steps, each fitting one branch and one
pull request into `cuda`:

1. This change, `cuda-backend-policy`: the policy, the choice, the calibration
   file and `le_gpu`.
2. `cuda-gpu-gradient`: a GPU Sobel, Scharr and Gaussian-derivative gradient
   with magnitude and direction behind `GradientI`, one that follows the policy
   (`auto` per image), the calibration command, benchmark rows for it, and its
   Python binding.
3. The exit measurement of M1, which only the owner of the GPUs can take: the
   calibration run on oxygen and the ZBook at sizes between 0.15 MP and 4K,
   recorded in `evaluation/performance/README.md`, and the default
   `min_pixels` moved to what it shows if it differs.

## Capabilities

### New Capabilities

- `gpu-backend-policy`: how the library decides between the CPU and CUDA for a
  piece of work, how that decision is overridden, and how a measured crossover
  replaces the default. It is the first capability of `libs/gpu`, so the change
  adds the `gpu-` prefix to the spec naming rule in `openspec/config.yaml`.

### Modified Capabilities

None.

## Impact

- Code: a new package `libs/gpu` (`BUILD.bazel`, `include/gpu/backend.hpp`,
  `include/gpu/calibration.hpp`, `src/`, `tests/`, `README.md`) and its Python
  bindings `libs/gpu/python/`; `python/BUILD.bazel` (the wheel's module list),
  `tools/cpp/coverage-floors.txt`, `openspec/config.yaml` (the `gpu-` prefix).
- Dependencies: `nlohmann_json` (already a dependency of `lib_algorithm`) for
  the calibration file; under the CUDA feature flag `@opencv_contrib//:cudaarithm`
  (already built), for the device count only. No new third-party dependency, so
  `docs/LICENSES.md` is unchanged.
- Documents: `README.md` (the package list) and `docs/BAZEL.md` (the CUDA
  section) describe CUDA as a benchmark-only flag and gain the switch.
  `docs/development/agent-tooling.md` and
  `docs/development/task-format.md` were listed by the lister only for the
  `openspec/config.yaml` path and stay accurate.
  Lister terms: `--path libs/gpu --path openspec/config.yaml --path
  python/BUILD.bazel --path tools/cpp/coverage-floors.txt --term LSFM_BACKEND
  --term BackendPolicy --term le_gpu --term min_pixels`.
- CI: `.github/workflows/cuda.yml` builds `//libs/...` with CUDA already, so the
  package is compiled with the flag there; GPU tests skip without a device.

## Decisions

- The package is `libs/gpu`, not part of `libs/imgproc`: the switch is read by
  every stage that gains a GPU path (gradient, edge sources, detectors), and a
  package of its own keeps `lib_imgproc` free of the CUDA flag. Its headers
  name no CUDA type and hold CUDA state behind a pointer in a source file, so
  the one library serves CUDA and CPU builds and a header never depends on a
  define that a consumer might forget.
- The switch chooses per operation and per call, from the pixel count and where
  the input lives, not once per program. The benchmark's results differ by
  operation (a 3x3 convolution loses where a 7x7 one wins), and a frame that is
  already on the GPU skips the copy that makes the CPU win. The pipeline-level
  choice of the plan (one backend for a whole detector) is built on top of this
  call in later milestones.
- A malformed `LSFM_BACKEND`, `LSFM_MIN_PIXELS` or `LSFM_CUDA_DEVICE` throws
  `std::invalid_argument` naming the variable and the value, instead of being
  ignored: a typo in `LSFM_BACKEND=cuada` that silently ran on the CPU would
  make a measurement look like a GPU result.
- `cuda` mode on a machine without a usable device falls back to the CPU and
  warns once on `std::cerr`, rather than throwing: a program built and tested
  with CUDA keeps running on a machine without a GPU, as the plan requires.
- Default `min_pixels` is 4 000 000 (see What Changes). It is a constant of the
  library with that evidence in its comment; the measured value that replaces it
  is the next change's and the owner's.
- A calibration's crossover is the smallest measured pixel count from which the
  GPU is faster at every larger measured count, by at least 5 %; `never` when
  it is not faster at the largest. Choosing a measured point, never one
  interpolated between a CPU win and a GPU win, keeps the rule conservative
  toward the CPU, which needs no device.
- Calibration applies to the device it was measured on, matched by name and
  compute capability. No ADR: nothing here outlives the plan's later
  milestones in a way they cannot change.
- Profile balanced: new behavior in a new package and a Python module, each task
  simple and fully specified, with one rule (the crossover) that needs a careful
  hand.
