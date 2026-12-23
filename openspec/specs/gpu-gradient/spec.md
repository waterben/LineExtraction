# gpu-gradient Specification

## Purpose
Defines a gradient operator that follows the backend policy of `libs/gpu`, the
equivalence of its GPU path to the CPU gradient, and the command that measures
its crossover on a machine.

## Requirements

### Requirement: The switched gradient follows the backend policy

`SwitchedGradient::process` SHALL ask `choose_backend` with the operation name
`gradient.<kind>.<kernel size>`, the pixel count of the image and an input that
is not on the GPU, and SHALL run the CPU gradient when it returns the CPU and the
GPU gradient when it returns CUDA. It MUST report the backend it ran last and
the reason of the choice.

#### Scenario: The CPU mode runs the CPU gradient

- **WHEN** the policy's mode is `cpu` and an image is processed
- **THEN** the gradient runs on the CPU and reports the CPU as its backend

#### Scenario: A build without CUDA runs on the CPU in every mode

- **WHEN** the build has no CUDA and the mode is `cuda` or `auto`
- **THEN** the gradient runs on the CPU and gives the same result as the CPU
  gradient of `lib_imgproc`

#### Scenario: A kernel the GPU cannot run stays on the CPU

- **WHEN** the gradient is a Gaussian derivative whose kernel has more than 31
  taps and the mode is `cuda`
- **THEN** the gradient runs on the CPU and the reason names the kernel size

#### Scenario: A Sobel the backends could round differently stays on the CPU

- **WHEN** the gradient is a Sobel of 9 taps or more, whose scaled weights have fractions,
  and the mode is `cuda`
- **THEN** the gradient runs on the CPU and the reason names the rounding

#### Scenario: A response that is not exact in float stays on the CPU

- **WHEN** the gradient is a Gaussian derivative whose response to an 8-bit image can
  exceed 2^24 and the mode is `cuda`
- **THEN** the gradient runs on the CPU and the reason names the response

#### Scenario: An image the kernel reaches across stays on the CPU

- **WHEN** an image side is no larger than half the kernel's taps and the mode is
  `cuda`
- **THEN** the gradient runs on the CPU, because the GPU's border handling
  differs from the CPU's there

#### Scenario: A region of a larger image stays on the CPU

- **WHEN** the image is a region of a larger one and the mode is `cuda`
- **THEN** the gradient runs on the CPU, which reads the pixels around the
  region from its parent

#### Scenario: A device error falls back to the CPU

- **WHEN** the device fails while processing an image
- **THEN** the image runs on the CPU, the reason names the failure and no
  half-written result is returned

### Requirement: The GPU gradient equals the CPU gradient

For a Sobel, Scharr or Gaussian derivative, the GPU path SHALL use the kernels
of the CPU derivative of `lib_imgproc` and the same border handling
(`BORDER_REFLECT_101`). Its `gx` and `gy` MUST be equal to the CPU's, and its
magnitude and direction MUST be computed from those saturated `short` values,
as the CPU does. Its magnitude MUST equal the CPU's L2 magnitude to within a relative error of
`1e-5`, and its direction MUST equal the CPU's `atan2` direction to within
`1e-4` radians, modulo a full turn.

#### Scenario: The device results match the CPU results

- **WHEN** a device is usable, the mode is `cuda` and a test image is processed
  with each of the three kinds
- **THEN** `gx` and `gy` are equal to the CPU's, and the magnitude and the
  direction are within the stated tolerances

### Requirement: The derivative classes expose their kernels

`SobelDerivative`, `ScharrDerivative` and `GaussianDerivative` SHALL return
their two separable kernels, so that another backend applies the same filter.
The kernels MUST be those their `process` applies.

#### Scenario: Applying the exposed kernels gives the derivative

- **WHEN** the exposed kernels are applied with `cv::sepFilter2D` to an image
- **THEN** the result equals the `process` output of the derivative

### Requirement: The calibration command measures the crossover

`calibrate_gradient` SHALL time, for each gradient kind and kernel size it is
given and for each image size it is given, the CPU path and the GPU path
(upload, filter, magnitude, direction and the downloads), take the median of
the repetitions, and return a `Calibration` for the named device whose
operations hold those samples. With no usable device it MUST throw
`std::runtime_error` and write nothing. `lsfm_gpu_calibrate` SHALL write that
`Calibration` to the file the policy reads and print the crossovers it found.

#### Scenario: The timings become a calibration

- **WHEN** `calibrate_gradient` runs with a stub that returns fixed CPU and GPU
  times per size
- **THEN** the calibration holds one operation per kind and kernel size, with
  those samples and the crossover `find_crossover` gives for them

#### Scenario: A machine without a GPU cannot be calibrated

- **WHEN** no CUDA device is usable
- **THEN** the call throws `std::runtime_error` and the command writes no file

### Requirement: The switched gradient is available from Python

`le_gpu.SwitchedGradient` SHALL take a kind, a kernel size and a policy,
process a `uint8` image and return `gx`, `gy`, the magnitude and the direction
as arrays, and report the backend of the last call.

#### Scenario: Python gets the CPU result in the CPU mode

- **WHEN** an image is processed from Python with mode `cpu`
- **THEN** the arrays equal the CPU gradient's and `backend` is `cpu`
