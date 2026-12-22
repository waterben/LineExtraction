# gpu-lbd Specification

## Purpose
The LBD line descriptor on the CPU or on a CUDA device: how it follows the
backend policy, which images and lines it takes, how its device descriptors
relate to the CPU's, how its crossover is measured, and its Python binding.

## Requirements

### Requirement: The switched LBD descriptor follows the backend policy

`SwitchedLbd::describe` SHALL ask `choose_backend` with the operation name
`lbd.<bands>x<band width>`, the number of pixels the descriptors sample (over
the lines, the length in whole pixels times bands times band width) and an input
that is not on the GPU, and SHALL compute on the backend it returns. It MUST
report the backend it ran last and the reason of the choice. It SHALL run on the
CPU in every mode where no pixel is sampled and where the device fails.

#### Scenario: The CPU mode runs on the CPU

- **WHEN** the policy's mode is `cpu`
- **THEN** the descriptors are computed on the CPU and the CPU is reported

#### Scenario: A build without CUDA runs on the CPU in every mode

- **WHEN** the build has no CUDA and the mode is `cuda` or `auto`
- **THEN** the descriptors are computed on the CPU

#### Scenario: The sampled pixels reach the threshold

- **WHEN** the mode is `auto`, a device is usable, no calibration holds the
  operation and the sampled pixels reach `min_pixels`
- **THEN** the policy chooses CUDA, and one pixel fewer chooses the CPU

#### Scenario: There is nothing to sample

- **WHEN** the lines are none, or all shorter than one pixel, and the mode is
  `cuda`
- **THEN** the call reports the CPU with a reason of its own

#### Scenario: The device fails

- **WHEN** the policy chooses CUDA and the device raises an error
- **THEN** the call returns the CPU's descriptors, reports the CPU and gives the
  error in the reason

### Requirement: The CPU path is the CPU descriptor

On the CPU `describe` SHALL return a `CV_32FC1` matrix with one row per line, in
the order of the lines, holding what `FdcLBD` of `lib_lfd` gives for the same
gradient images, bands and band width. No line SHALL give a matrix with no row
and the descriptor's number of columns. The gradient images MUST both be
`CV_16SC1` or both `CV_32FC1`, of one size and, where there is a line, not
empty; without a line, two empty images of any type are accepted. Other images,
a line that is not finite, a line whose region reaches beyond 2^24 pixels from
the origin, and bands or a band width outside 1 to 100 MUST be refused with
`std::invalid_argument`.

#### Scenario: Equal to `FdcLBD`

- **WHEN** lines of several lengths and directions, some leaving the image, are
  described on the CPU from `short` and from `float` gradients
- **THEN** every value equals that of `FdcLBD`

#### Scenario: Bad input is refused

- **WHEN** the gradient images differ in size or type, or a line is not finite
- **THEN** the call throws `std::invalid_argument`

### Requirement: The GPU descriptors equal the CPU descriptors

On a CUDA device `describe` SHALL return the CPU path's descriptors value for
value, with a value that is not a number where the CPU path has one, in a build
whose CPU code does not fuse a multiplication and an addition.

#### Scenario: Device and CPU agree

- **WHEN** thousands of random lines, some leaving the image and some shorter
  than a pixel, are described on a device and on the CPU, from `short` and from
  `float` gradients and with several bands and band widths
- **THEN** every value is the same

#### Scenario: No device

- **WHEN** a device test runs on a machine without a CUDA device
- **THEN** it is skipped, or fails where `LSFM_REQUIRE_CUDA_DEVICE` is set

### Requirement: The calibration command measures the LBD descriptor

`lsfm_gpu_calibrate` SHALL time the LBD descriptor with nine bands of width
seven on the CPU and the GPU, copies included, at its descriptor counts and
write the operation `lbd.9x7`, whose sizes are numbers of sampled pixels, into
the calibration file it writes.

#### Scenario: The file holds the descriptor's crossover

- **WHEN** the command runs on a usable device
- **THEN** the written calibration holds `lbd.9x7` next to the other operations

### Requirement: The switched LBD descriptor is available from Python

`le_gpu.SwitchedLbd` SHALL compute the descriptors of a list of
`le_geometry.LineSegment` from two gradient arrays and return them as a
`float32` array, with the backend and the reason of the last call.

#### Scenario: Python computes on the CPU

- **WHEN** Python describes lines with mode `cpu`
- **THEN** the array equals what `le_lfd.FdcLBD` gives for the same gradients
