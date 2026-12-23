# gpu-line-detector Specification

## Purpose
Defines the line segment detector that runs whole on the CPU or on a CUDA
device, from the image to the segments: how it picks the backend, which settings
and results it has, how close the two backends agree, how its crossover is
measured, and how Python uses it.

## Requirements

### Requirement: The line chain detector follows the backend policy

`LsdChains::detect` SHALL ask `choose_backend` with the operation name
`lsd.chains`, the number of pixels of the image and an input that is not on the
GPU, and SHALL detect on the backend it returns. It MUST report the backend it ran
last and the reason of the choice. It SHALL run on the CPU in every mode for a
region of a larger image, for an image with a side of no more than half the
kernel's taps and where the device fails, and give that as the reason.

#### Scenario: The CPU mode runs on the CPU

- **WHEN** the policy's mode is `cpu`
- **THEN** the segments are found on the CPU and the CPU is reported

#### Scenario: A build without CUDA runs on the CPU in every mode

- **WHEN** the build has no CUDA and the mode is `cuda` or `auto`
- **THEN** the segments are found on the CPU

#### Scenario: The pixels reach the threshold

- **WHEN** the mode is `auto`, a device is usable, no calibration holds the
  operation and the image has `min_pixels` pixels
- **THEN** the policy chooses CUDA, and with a higher threshold it chooses the CPU

#### Scenario: A region of a larger image

- **WHEN** the mode is `cuda` and the image is a region of a larger one
- **THEN** the segments are found on the CPU and the reason names the region

#### Scenario: An image as small as the kernel

- **WHEN** the mode is `cuda` and the image has one row
- **THEN** it is detected on the CPU and the reason names the kernel's reach

#### Scenario: The device fails

- **WHEN** the policy chooses CUDA and the device raises an error
- **THEN** the call returns the CPU's segments, reports the CPU and gives the
  error in the reason

### Requirement: The line chain detector is a line segment detector with the settings of `LsdCC`

`LsdChains<FT>` SHALL derive from `LsdBase<FT>` and give the segments through its
interface. Its settings SHALL be the named values `nms_th_low`, `nms_th_high`,
`edge_min_pixels`, `split_error_distance` and `grad_kernel_size`, with `LsdCC`'s
defaults 0.004, 0.012, 10, 2 and 3. A threshold outside (0, 1], fewer than 2
pixels, an error distance that is not a positive finite number and a kernel of
other than 3 or 5 taps MUST be refused with `std::invalid_argument` and leave the
setting as it was. `detect` MUST refuse with `std::invalid_argument` an upper
threshold below the lower one, an image that is empty or not `CV_8UC1`, and one
with more than 32767 rows or columns; no lines of an earlier image remain then.

#### Scenario: Used through the base class

- **WHEN** a program detects through `LsdBase<float>` and reads the segments, the
  lines and the endpoints
- **THEN** all three have one entry per segment, of the last image only

#### Scenario: A setting changes the result

- **WHEN** a named value is set and an image is detected again
- **THEN** the segments are those of the new setting

#### Scenario: Bad input is refused

- **WHEN** a setting is out of range, or the image is a color image
- **THEN** `std::invalid_argument` is thrown

### Requirement: The device finds the segments of the CPU

On a CUDA device `detect` SHALL return as many segments as on the CPU, in the
same order, each with the same normal, distance and ends up to a tolerance for the
rounding of the fit, in a build whose CPU code does not fuse a multiplication and
an addition.

#### Scenario: Device and CPU agree

- **WHEN** images of several sizes are detected on a device and on the CPU, one
  after the other with one detector, with several settings
- **THEN** the segments agree

#### Scenario: No device

- **WHEN** a device test runs on a machine without a CUDA device
- **THEN** it is skipped, or fails where `LSFM_REQUIRE_CUDA_DEVICE` is set

### Requirement: The calibration command measures the line chain detector

`lsfm_gpu_calibrate` SHALL time the detector with its default settings on the CPU
and the GPU, copies included, at its image sizes on an image of random line
strokes under weak noise and write the operation `lsd.chains`, whose sizes are
numbers of pixels, into the calibration file it writes.

#### Scenario: The file holds the detector's crossover

- **WHEN** the command runs on a usable device
- **THEN** the written calibration holds `lsd.chains` next to the other operations

#### Scenario: The detector is timed on lines under weak noise

- **WHEN** the image of the timing is drawn
- **THEN** its ground carries noise of up to 8 gray levels, and the detector finds
  line segments in it

### Requirement: The line chain detector is available from Python

`le_gpu.LsdChains` SHALL be a `le_lsd.LsdBase` that takes the settings and a
`BackendPolicy`, detects in a two-dimensional `uint8` array and gives the segments
as `le_geometry.LineSegment`, with the backend and the reason of the last call.
Another array MUST be refused with `ValueError`.

#### Scenario: Python detects on the CPU

- **WHEN** Python detects a drawn rectangle with mode `cpu`
- **THEN** it reads the four sides as segments, and `backend` is `cpu`
