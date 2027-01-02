# gpu-line-matcher Specification

## Purpose
The stereo and motion line matchers on the CPU or on a CUDA device: how they follow the
backend policy, which matches they return, which input they refuse, how their crossover
is measured, and their Python binding.

## Requirements

### Requirement: The switched line matchers follow the backend policy

`SwitchedStereoLineMatcher` and `SwitchedMotionLineMatcher` SHALL ask `choose_backend`
once per call with the operation name `match.stereo` or `match.motion` and the number of
line pairs, the product of the two line counts, and SHALL run all stages on the backend it
returns. They MUST report the backend they ran last and the reason of the choice. They
SHALL run on the CPU in every mode where there is no pair of lines and where the device
fails.

#### Scenario: The CPU mode runs on the CPU

- **WHEN** the policy's mode is `cpu`
- **THEN** the lines are matched on the CPU and the CPU is reported

#### Scenario: There is no pair

- **WHEN** one of the two sets has no line and the mode is `cuda`
- **THEN** the call returns no match and reports the CPU with a reason of its own

#### Scenario: The device fails

- **WHEN** the policy chooses CUDA and the device raises an error
- **THEN** the call returns the CPU's matches, reports the CPU and gives the error in the
  reason

### Requirement: The matches are those of the CPU matchers

The switched matchers SHALL return the matches `StereoLineMatcher` and `MotionLineMatcher`
give with the same settings, sorted by the first line, each with the distance of its two
descriptors: the pairs of the line filter whose lines are each other's nearest, for stereo
at no more than the largest distance where one is set, for motion at no more than the mean
of the previous lines' smallest distances. Two distances that agree up to their last bits
MAY be ranked differently than by the CPU matchers, and of candidates at the same distance
the one with the smallest index MUST be the nearest. A pair whose distance is not a number
MUST NOT take part. The descriptors SHALL be computed from the two gradients and the image
of each side, or be given by the caller. Input that the line filters or the left-right
descriptor refuse, and descriptors that are not one `CV_32FC1` row of 40 values per line,
MUST be refused with `std::invalid_argument`.

#### Scenario: Equal to the CPU matchers

- **WHEN** the lines of two views of a textured scene are matched with several settings
- **THEN** the pairs are those of `StereoLineMatcher` and of `MotionLineMatcher`, and the
  distances agree up to rounding

#### Scenario: Given descriptors

- **WHEN** the descriptors of `SwitchedLrDescriptor` are given instead of the images
- **THEN** the matches are the same

#### Scenario: Equal distances

- **WHEN** two right lines are the same and match a left line
- **THEN** the match names the one with the smaller index

#### Scenario: Bad input is refused

- **WHEN** a line is not finite, the images differ in size, or a descriptor row is missing
- **THEN** `std::invalid_argument` is thrown

### Requirement: The GPU matches equal the CPU matches

On a CUDA device the switched matchers SHALL return the CPU path's list, pair for pair and
with distances equal to the last bit, given a CPU build that fuses no multiplication and
addition.

#### Scenario: Device and CPU agree

- **WHEN** thousands of lines of two views are matched on a device and on the CPU with
  several settings, from images and from descriptors
- **THEN** the two lists are the same

#### Scenario: More pairs than expected

- **WHEN** nearly every pair passes the filter
- **THEN** the device returns the CPU's matches

### Requirement: The calibration command measures the line matchers

`lsfm_gpu_calibrate` SHALL time both matchers from images on the CPU and the GPU, copies
included, at its descriptor counts, each as many lines on both sides, and write the
operations `match.stereo` and `match.motion`, whose sizes are numbers of line pairs, into
the calibration file it writes. The lines SHALL be those of two views of one scene, in
which every line has a partner.

#### Scenario: The file holds the matchers' crossovers

- **WHEN** the command runs on a usable device
- **THEN** the written calibration holds `match.stereo` and `match.motion` next to the
  other operations

### Requirement: The switched line matchers are available from Python

`le_gpu.SwitchedStereoLineMatcher` and `le_gpu.SwitchedMotionLineMatcher` SHALL give the
matches of two lists of `le_geometry.LineSegment` as an `int32` array of two columns and a
`float32` array of distances, with the backend and the reason of the last call.

#### Scenario: Python matches on the CPU

- **WHEN** Python matches two lists of lines with mode `cpu`
- **THEN** each line is matched with its moved copy
