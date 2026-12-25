# gpu-line-filters Specification

## Purpose
The line pair filters of the stereo and motion matchers on the CPU or on a CUDA
device: how they follow the backend policy, which line pairs they return and in
which order, which lines and settings they refuse, how their crossover is measured,
and their Python binding.

## Requirements

### Requirement: The switched line filters follow the backend policy

`SwitchedStereoLineFilter::candidates` and `SwitchedMotionLineFilter::candidates`
SHALL ask `choose_backend` with the operation name `filter.stereo` or
`filter.motion`, the number of pairs (the product of the two line counts) and an input that is not on the GPU, and SHALL compute on
the backend it returns. They
MUST report the backend they ran last and the reason of the choice. They SHALL
run on the CPU in every mode where there is no pair and where the device fails.

#### Scenario: The CPU mode runs on the CPU

- **WHEN** the policy's mode is `cpu`
- **THEN** the pairs are chosen on the CPU and the CPU is reported

#### Scenario: A build without CUDA runs on the CPU in every mode

- **WHEN** the build has no CUDA and the mode is `cuda` or `auto`
- **THEN** the pairs are chosen on the CPU

#### Scenario: The pairs reach the threshold

- **WHEN** the mode is `auto`, a device is usable, no calibration holds the
  operation and the number of pairs reaches a `min_pixels` the caller set
- **THEN** the policy chooses CUDA, and one line fewer chooses the CPU

#### Scenario: Few lines stay on the CPU without a calibration

- **WHEN** the mode is `auto`, a device is usable, no calibration holds the operation,
  `min_pixels` is the default and there are 300 lines per side
- **THEN** the policy chooses the CPU

#### Scenario: There is no pair

- **WHEN** one of the two sets has no line and the mode is `cuda`
- **THEN** the call returns no pair and reports the CPU with a reason of its own

#### Scenario: The device fails

- **WHEN** the policy chooses CUDA and the device raises an error
- **THEN** the call returns the CPU's pairs, reports the CPU and gives the error
  in the reason

### Requirement: The CPU path gives the pairs of the CPU filters

On the CPU `candidates` SHALL return the pairs that `StereoLineFilter::create` and
`MotionLineFilter::create`, called with match counts, give for the same lines and
settings, each once, sorted by the index of the first line and then by that of the
second. The motion filter SHALL take the movement of the image between the two frames,
and the largest distance of two lines in pixels, 200 by default and 0 for no limit,
which is measured after that movement. A spec outside the range the CPU filter accepts,
or not finite, or without an image size, or with a negative angle or distance, MUST be
refused with `std::invalid_argument`, and so MUST a line that is not finite or reaches
beyond 2^24 pixels from the origin, for a line of the previous frame also after the
movement. A line that leaves the image SHALL be accepted.

#### Scenario: Equal to the CPU filters

- **WHEN** two sets of lines in many directions are filtered on the CPU with
  several settings
- **THEN** the pairs are those of `create`

#### Scenario: Directions on both sides of zero degrees

- **WHEN** a line of 1 degree and one of 359 degrees are compared with a largest
  difference of 3 degrees
- **THEN** the motion filter keeps the pair

#### Scenario: One near end keeps a motion pair

- **WHEN** the start points of two lines are farther apart than the largest distance and
  their end points are not
- **THEN** the motion filter keeps the pair, and leaves it out where both are farther
  apart

#### Scenario: Bad input is refused

- **WHEN** the image height is zero, the overlap is above one, or a line is not
  finite
- **THEN** `std::invalid_argument` is thrown

#### Scenario: A line leaves the image

- **WHEN** the movement carries a line of the previous frame out of the image, or a line
  of the new frame lies far outside it
- **THEN** the motion filter returns the pairs of `create`, none for a line more than one
  cell of the grid outside the image

### Requirement: The GPU pairs equal the CPU pairs

On a CUDA device `candidates` SHALL return the CPU path's list, pair for pair,
given a CPU build that fuses no multiplication and addition.

#### Scenario: Device and CPU agree

- **WHEN** thousands of random lines and shifted copies of them, some leaving the
  image, are filtered on a device and on the CPU with several settings
- **THEN** the two lists are the same

#### Scenario: No device

- **WHEN** a device test runs on a machine without a CUDA device
- **THEN** it is skipped, or fails where `LSFM_REQUIRE_CUDA_DEVICE` is set

### Requirement: The calibration command measures the line filters

`lsfm_gpu_calibrate` SHALL time both filters on the CPU and the GPU, copies
included, at its descriptor counts, each as many lines on both sides, and write
the operations `filter.stereo` and `filter.motion`, whose sizes are numbers of
pairs, into the calibration file it writes.

#### Scenario: The file holds the filters' crossovers

- **WHEN** the command runs on a usable device
- **THEN** the written calibration holds `filter.stereo` and `filter.motion` next
  to the other operations

### Requirement: The switched line filters are available from Python

`le_gpu.SwitchedStereoLineFilter` and `le_gpu.SwitchedMotionLineFilter` SHALL
give the pairs of two lists of `le_geometry.LineSegment` as an `int32` array of
two columns, with the backend and the reason of the last call.

#### Scenario: Python filters on the CPU

- **WHEN** Python filters two lists of lines with mode `cpu`
- **THEN** the array holds the pairs in order, all of which
  `le_lfd.StereoLineFilter` accepts for the stereo filter
