# Proposal

## Why

`libs/gpu` decides between the CPU and CUDA, but nothing asks it yet. The first
thing to ask it is the gradient: every edge source and detector starts from the
image gradient, and the GPU benchmark already times a Sobel filter on the card.
A gradient that follows the policy per image, one that falls back to the same
CPU code the library has today, is the smallest piece of the pipeline that shows
whether the switch pays. The crossover between 0.15 MP and 2.1 MP is not
measured, so the change also brings the command that measures it on a machine
and writes the file the policy reads.

## What Changes

- `lsfm::SwitchedGradient` (header `gpu/gradient.hpp`, in `lib_gpu`) is a
  `GradientI<uchar, short, float, float>` for the Sobel, Scharr and Gaussian
  derivatives. For each `process(img)` it asks `choose_backend` with the
  operation name `gradient.<kind>.<kernel size>` and the image's pixel count,
  and runs either the existing CPU `DerivativeGradient` or the same
  separable filter on the GPU, with magnitude (L2) and direction (`atan2`,
  radians) computed on the GPU as well. It reports which backend ran last.
- The GPU path uses the very kernels of the CPU class: the three derivative
  classes of `lib_imgproc` gain read-only accessors for their two separable
  kernels, so the filter on the GPU and the filter on the CPU cannot drift
  apart. The CPU output is the reference: `gx` and `gy` are equal, the
  magnitude differs by float rounding, the direction by float rounding of
  `atan2`.
- A GPU Gaussian kernel is limited by OpenCV's CUDA filters to 32 taps. A
  Gaussian derivative with a larger kernel runs on the CPU in every mode, and
  says so in the reason of the choice.
- `calibrate_gradient` (header `gpu/calibrate.hpp`) times the CPU and the GPU
  path of each gradient kind over a list of image sizes, copies included, and
  returns a `Calibration` for the device. `lsfm_gpu_calibrate` is the command
  that runs it and writes the file to the path the policy reads; `le_gpu`
  exposes the same function.
- `le_gpu.SwitchedGradient` is the Python binding: `process` takes a
  `uint8` array and `gx`, `gy`, `magnitude`, `direction` and `backend` read
  back.
- `evaluation/performance` gets benchmark rows for the switched gradient in each
  mode (`cpu`, `cuda`, `auto`) next to the existing Sobel rows.

Non-goals:

- No device-resident input or output: headers name no CUDA type, so the input
  is a host image and the results are host images. The `on_device` path of the
  policy is for the later steps that chain stages on the GPU.
- No other derivative (Roberts, Prewitt, Laplace), no other pixel type than
  8-bit input, no other magnitude or direction policy than L2 and `atan2`.
- No change to any detector or edge source: nothing in `libs/edge`, `libs/lsd`
  or `libs/lfd` is switched to this class yet.
- No measurement. The calibration run on the machines with a GPU, and the
  decision to move the default `min_pixels`, are the owner's.
- No GPU in the cloud session that builds this: every test that needs a device
  skips without one, and what they check is stated under Impact.

## Sequence

This is step 2 of three of the CUDA plan's M1. Step 1 (`cuda-backend-policy`)
is on `cuda`; step 3 is the owner's calibration run with the command this change
brings.

## Capabilities

### New Capabilities

- `gpu-gradient`: a gradient operator that follows the backend policy, its
  equivalence to the CPU gradient, and the calibration command that measures its
  crossover.

### Modified Capabilities

None. The policy's own requirements are unchanged: `calibrate_gradient` fills
the `Calibration` the policy already reads.

## Impact

- Code: `libs/gpu` (`include/gpu/gradient.hpp`, `include/gpu/calibrate.hpp`,
  sources, tests, a binary, `BUILD.bazel`, `README.md`), `libs/gpu/python`,
  `libs/imgproc/include/imgproc/derivative.hpp` (kernel accessors),
  `evaluation/performance` (benchmark rows), `tools/cpp/coverage-floors.txt`
  if the floor needs it.
- Dependencies: `lib_gpu` depends on `lib_imgproc`; under the CUDA flag also on
  `@opencv_contrib//:cudaarithm` and `:cudafilters`, both already built. No new
  third-party dependency, so `docs/LICENSES.md` is unchanged.
- Documents: `libs/gpu/README.md` and `libs/gpu/python/README.md` gain the
  gradient and the command; `docs/BAZEL.md` and `evaluation/performance/README.md`
  name the command and the benchmark rows. `README.md`'s row for `gpu/` stays
  accurate. `evaluation/performance/README.md` is made stale by the new rows
  (task 4.2 updates its `gpuGradient.cpp` line). `libs/imgproc/README.md`,
  `openspec/specs/evaluation-gpu-benchmark/spec.md` (the new rows add to what it
  requires) and `docs/development/ci.md` stay accurate.
  Lister terms: `--path libs/gpu --path libs/imgproc/include/imgproc/derivative.hpp
  --path evaluation/performance --term SwitchedGradient --term lsfm_gpu_calibrate
  --term calibrate_gradient`.
- CI: `.github/workflows/cuda.yml` compiles the GPU path with CUDA; the cases
  that run on the card are `test_switched_gradient`'s device cases, which skip
  without one and run on the GPU runners (label `ci:gpu`). Until a run there, the
  equivalence of the GPU path to the CPU path is unproven by CI.

## Decisions

- `SwitchedGradient` lives in `lib_gpu` and `lib_gpu` depends on `lib_imgproc`,
  not the other way round: `lib_imgproc` stays free of the switch and of CUDA,
  and a consumer that wants the switch takes `lib_gpu`. The result types are
  fixed (`uchar`, `short`, `float`, `float`): the CPU class has the same
  defaults, and a template over the types would multiply the GPU filters for
  no consumer.
- The operation name carries the kernel size (`gradient.sobel.3`,
  `gradient.gaussian.7`): a 3x3 filter loses to the CPU where a 31-tap one wins,
  as the benchmark shows for convolutions, so each has its own calibrated
  crossover.
- The GPU filters use the kernels of the CPU classes, read through accessors,
  rather than OpenCV's own `createSobelFilter`: the CPU Gaussian kernel is
  rounded to `short` and scaled, and a second definition of it on the GPU would
  differ in the last digit and make the two backends disagree on which pixel is
  an edge.
- Direction on the GPU is `cv::cuda::phase` (0 to 2 pi) folded into `atan2`'s
  range (-pi to pi] by one masked subtraction, so `direction()` has the CPU's
  range. The two differ by float rounding; the tests compare modulo 2 pi so an
  angle at the wrap between pi and -pi cannot fail them.
- A kernel the GPU cannot run falls back to the CPU in every mode, including
  `cuda`, with the reason in the choice. A `cuda` request that silently
  returned a different result would be worse; one that runs on the CPU and says
  why matches the policy's own fallback.
- The calibration command measures the CPU path as `SwitchedGradient` runs it in
  mode `cpu` (OpenCV's own threading) and the GPU path including the upload and
  the downloads, because that is what a caller with a host image pays. A chained
  pipeline that keeps the image on the card has a different crossover, which a
  later change measures with the `on_device` path.
- Profile balanced: new behavior across two packages and a command, with a
  numeric equivalence rule that needs a careful hand and cannot be run on a GPU
  in the session that writes it.
