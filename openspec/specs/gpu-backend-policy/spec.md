# gpu-backend-policy Specification

## Purpose
Defines how the library decides between the CPU and CUDA for one piece of
work: the policy that holds the decision's inputs, the rule that applies it, the
overrides a program and its environment have, and the calibration that
replaces the default threshold with a measurement of the machine.

## Requirements

### Requirement: A policy chooses the backend of one piece of work

`choose_backend` SHALL return the backend, CPU or CUDA, and the reason for it,
for a piece of work described by its operation name, its pixel count and
whether its input is already on the GPU. In mode `cpu` it MUST return the CPU.
In mode `cuda` it MUST return CUDA when a usable device exists and the CPU
otherwise. In mode `auto` it MUST return the CPU when no usable device exists,
CUDA when the input is already on the GPU, and otherwise CUDA exactly when the
pixel count is at least the threshold of the operation.

#### Scenario: The CPU mode never uses the GPU

- **WHEN** the mode is `cpu`, a device is usable and the input is on the GPU
- **THEN** the choice is the CPU

#### Scenario: Auto stays on the CPU below the threshold

- **WHEN** the mode is `auto`, a device is usable, `min_pixels` is 4 000 000, no
  calibration is loaded and the work has 2 073 600 pixels and its input on the
  CPU
- **THEN** the choice is the CPU, and at 4 000 000 pixels it is CUDA

#### Scenario: Auto uses the GPU for an input already on it

- **WHEN** the mode is `auto`, a device is usable and the work has 100 pixels
  with its input on the GPU
- **THEN** the choice is CUDA

#### Scenario: Auto without a device is the CPU

- **WHEN** the mode is `auto` and no device is usable
- **THEN** the choice is the CPU, whatever the pixel count

#### Scenario: A CUDA request without a device falls back with a warning

- **WHEN** the mode is `cuda` and no device is usable
- **THEN** the choice is the CPU, its reason says that CUDA was requested but is
  unavailable, and the warning is printed to `std::cerr` once however many
  choices follow

### Requirement: The environment overrides the default policy

`BackendPolicy::from_environment` SHALL read the mode from `LSFM_BACKEND`
(`auto`, `cpu` or `cuda`), `min_pixels` from `LSFM_MIN_PIXELS` (a non-negative
integer) and the device from `LSFM_CUDA_DEVICE` (a non-negative integer), leave
a field at its default when its variable is unset, and throw
`std::invalid_argument` naming the variable and its value when a variable is
set to something else.

#### Scenario: Variables set the fields

- **WHEN** `LSFM_BACKEND` is `cpu`, `LSFM_MIN_PIXELS` is `500000` and
  `LSFM_CUDA_DEVICE` is `1`
- **THEN** the policy has mode `cpu`, `min_pixels` 500 000 and device 1

#### Scenario: Unset variables leave the defaults

- **WHEN** none of the three variables is set
- **THEN** the policy has mode `auto`, `min_pixels` 76 800 and device 0

#### Scenario: A malformed value is an error

- **WHEN** `LSFM_BACKEND` is `cuada`
- **THEN** the call throws `std::invalid_argument` whose message names
  `LSFM_BACKEND` and `cuada`

### Requirement: A build without CUDA runs the same API on the CPU

In a build without the CUDA feature flag every function of the package SHALL
exist and behave as on a machine without a usable device: `cuda_available()` is
false, `cuda_device_count()` is 0, and no choice is CUDA.

#### Scenario: The CPU build never offers the GPU

- **WHEN** the package is built without `--//tools/bazel/features:cuda=true` and
  the mode is `cuda`
- **THEN** `cuda_available()` is false and the choice is the CPU

### Requirement: A calibration replaces the default threshold

A `Calibration` SHALL hold, per operation name, timed samples (pixel count, CPU
milliseconds, GPU milliseconds) and the crossover found in them, for one named
device. The crossover SHALL be the smallest sampled pixel count from which the
GPU time is at most 95 % of the CPU time at that count and at every larger
sampled count, and `never` when that does not hold at the largest count. In
mode `auto`, the threshold of an operation MUST be the crossover of a loaded
calibration for the current device when it has one for that operation, and
otherwise `min_pixels`, or the operation's own default threshold where
`min_pixels` is the library's default.

#### Scenario: The crossover is the start of the last GPU win

- **WHEN** the samples are 150 000 px (CPU 0.1 ms, GPU 0.4 ms), 1 000 000 px
  (CPU 1.0 ms, GPU 0.9 ms), 2 073 600 px (CPU 1.5 ms, GPU 2.0 ms) and
  8 294 400 px (CPU 9.0 ms, GPU 4.0 ms)
- **THEN** the crossover is 8 294 400 px

#### Scenario: A GPU that never wins has no crossover

- **WHEN** the GPU is slower than the CPU at the largest sampled count
- **THEN** the crossover is `never`, and `auto` chooses the CPU for any pixel
  count whose input is on the CPU

#### Scenario: A calibrated operation overrides min_pixels

- **WHEN** the calibration for `gradient.sobel.3` has the crossover 1 000 000
  and `min_pixels` is 4 000 000
- **THEN** `auto` chooses CUDA for 1 500 000 pixels of `gradient.sobel.3` and the
  CPU for 1 500 000 pixels of an operation the calibration does not name

### Requirement: A calibration is stored as a file for its device

A calibration SHALL be written to and read from a JSON file without loss: the
device, every operation, every sample and every crossover read back equal to
what was written, and the crossover `never` as well. A file whose format
version or content is not valid MUST throw `std::runtime_error` naming the
file. The calibration applied by default SHALL be the file named by
`LSFM_CALIBRATION`, else the per-user default file, and only when its device
matches the current one, by name and compute capability; a file for another
device is ignored with a warning printed once.

#### Scenario: A calibration survives a round trip

- **WHEN** a calibration with two operations, one with the crossover `never`, is
  written to a file and read back
- **THEN** the read calibration equals the written one

#### Scenario: A calibration for another device is ignored

- **WHEN** the file's device name differs from the current device's
- **THEN** no calibration is applied and `auto` uses `min_pixels`

#### Scenario: A corrupt file is an error naming it

- **WHEN** the file holds text that is not a calibration
- **THEN** reading it throws `std::runtime_error` whose message names the file

### Requirement: The Python module exposes the switch

The Python module `le_gpu` SHALL expose `BackendPolicy`, `choose_backend`,
`cuda_available`, `cuda_device_count` and `Calibration` with the behavior above,
and `BackendPolicy.from_environment` MUST raise `ValueError` for a malformed
variable.

#### Scenario: The policy chooses from Python

- **WHEN** Python builds a `BackendPolicy(mode="cpu")` and calls `choose_backend`
  for 8 294 400 pixels
- **THEN** the backend is `"cpu"`

#### Scenario: A malformed variable raises ValueError

- **WHEN** `LSFM_MIN_PIXELS` is `-3` and Python calls
  `BackendPolicy.from_environment()`
- **THEN** a `ValueError` naming `LSFM_MIN_PIXELS` is raised

### Requirement: An operation can have a default threshold of its own

`default_min_pixels` SHALL give the default threshold of an operation by its name: a
measured value for the line filters and the line matchers, and the library's default of
76 800 for every other. In mode `auto` that value MUST be the threshold where no calibration holds the operation and the
policy's `min_pixels` is that library default. A calibration and a changed
`min_pixels` MUST both take precedence over it.

#### Scenario: The operation's default holds without other settings

- **WHEN** the mode is `auto`, a device is usable, no calibration is loaded and
  `min_pixels` is unchanged
- **THEN** `filter.stereo` with one pair fewer than its default threshold chooses the CPU,
  and with as many pairs as that CUDA

#### Scenario: A changed min_pixels replaces it

- **WHEN** the same work is asked for with `min_pixels` 500
- **THEN** 500 pairs choose CUDA

#### Scenario: A calibration replaces it

- **WHEN** a calibration gives the operation a crossover of twice its default threshold
- **THEN** as many pairs as the default threshold choose the CPU

### Requirement: Equality with the CPU is promised without fast-math

Where a specification of a GPU stage says that its results equal the CPU's, the
equality SHALL hold in a build whose CPU code neither fuses a multiplication and
an addition nor reorders a sum, as the default build and `--config=safe` are on
x86-64. A build with fast-math, as `--config=release` is, MAY differ from it in
the last digits, MAY keep a line, a pair or a match that lies right on a limit on
one side only, and MAY differ in the descriptor values and match distances that
come from samples right between two pixels.

#### Scenario: A release build compares with a tolerance

- **WHEN** the tests that compare CPU and GPU code run in a build with fast-math
- **THEN** they accept differences in the last digits, pairs right on a limit and
  a small share of other descriptor values and distances, and in a build without
  fast-math they still compare exactly
