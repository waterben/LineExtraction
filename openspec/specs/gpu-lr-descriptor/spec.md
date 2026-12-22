# gpu-lr-descriptor Specification

## Purpose
The left-right line descriptor of the stereo and motion matchers on the CPU or on
a CUDA device: how it follows the backend policy, which images, lines and steps
it takes, how its device descriptors relate to the CPU's, how its crossover is
measured, and its Python binding.

## Requirements

### Requirement: The switched left-right descriptor follows the backend policy

`SwitchedLrDescriptor::describe` SHALL ask `choose_backend` with the operation
name `lr.grad_img`, the number of positions the descriptors sample (over the
lines, the steps along the line times four rows) and an input that is not on the
GPU, and SHALL compute on the backend it returns. It MUST report the backend it
ran last and the reason of the choice. It SHALL run on the CPU in every mode
where no position is sampled and where the device fails.

#### Scenario: The CPU mode runs on the CPU

- **WHEN** the policy's mode is `cpu`
- **THEN** the descriptors are computed on the CPU and the CPU is reported

#### Scenario: A build without CUDA runs on the CPU in every mode

- **WHEN** the build has no CUDA and the mode is `cuda` or `auto`
- **THEN** the descriptors are computed on the CPU

#### Scenario: The sampled positions reach the threshold

- **WHEN** the mode is `auto`, a device is usable, no calibration holds the
  operation and the sampled positions reach `min_pixels`
- **THEN** the policy chooses CUDA, and one position fewer chooses the CPU

#### Scenario: There is nothing to sample

- **WHEN** there is no line, or the step is longer than every line's length in
  whole pixels, and the mode is `cuda`
- **THEN** the call reports the CPU with a reason of its own

#### Scenario: The device fails

- **WHEN** the policy chooses CUDA and the device raises an error
- **THEN** the call returns the CPU's descriptors, reports the CPU and gives the
  error in the reason

### Requirement: The CPU path is the CPU descriptor

On the CPU `describe` SHALL return a `CV_32FC1` matrix with one row of 40 values
per line, in the order of the lines, holding what `FdcGenericLR` with the default
`GchGradImgInterpolate` gives for the same images, offset, direction and step. No
line SHALL give a matrix with no row and 40 columns. The images MUST be two
`CV_16SC1` gradients and a `CV_8UC1` image, or all three `CV_32FC1`, of one size
and, where there is a line, not empty; without a line, three empty images of any
type are accepted. Other images, a spec or a line that is not finite, a step that
is not positive or gives more than 2^24 positions on a row, and a line whose rows
reach beyond 2^24 pixels from the origin MUST be refused with
`std::invalid_argument`.

#### Scenario: Equal to `FdcGenericLR`

- **WHEN** lines of several lengths and directions, some leaving the image, are
  described on the CPU from both kinds of images and with several offsets,
  directions and steps
- **THEN** every value equals that of `FdcGenericLR`

#### Scenario: Bad input is refused

- **WHEN** the images differ in size, their types do not fit together, a line is
  not finite, or the step is zero
- **THEN** `std::invalid_argument` is thrown

### Requirement: The GPU descriptors equal the CPU descriptors

On a CUDA device `describe` SHALL return the CPU path's descriptors value for
value, with a value that is not a number where the CPU path has one, in a build
whose CPU code does not fuse a multiplication and an addition.

#### Scenario: Device and CPU agree

- **WHEN** thousands of random lines, some leaving the image and some shorter
  than a pixel, are described on a device and on the CPU, from both kinds of
  images and with several offsets, directions and steps
- **THEN** every value is the same

#### Scenario: No device

- **WHEN** a device test runs on a machine without a CUDA device
- **THEN** it is skipped, or fails where `LSFM_REQUIRE_CUDA_DEVICE` is set

### Requirement: The calibration command measures the left-right descriptor

`lsfm_gpu_calibrate` SHALL time the left-right descriptor with its default spec
on the CPU and the GPU, copies included, at its descriptor counts and write the
operation `lr.grad_img`, whose sizes are numbers of sampled positions, into the
calibration file it writes.

#### Scenario: The file holds the descriptor's crossover

- **WHEN** the command runs on a usable device
- **THEN** the written calibration holds `lr.grad_img` next to the other
  operations

### Requirement: The switched left-right descriptor is available from Python

`le_gpu.SwitchedLrDescriptor` SHALL compute the descriptors of a list of
`le_geometry.LineSegment` from two gradient arrays and an image array and return
them as a `float32` array, with the backend and the reason of the last call.

#### Scenario: Python computes on the CPU

- **WHEN** Python describes lines with mode `cpu`
- **THEN** the array equals what `le_lfd.FdcGenericLR` gives for the same images
