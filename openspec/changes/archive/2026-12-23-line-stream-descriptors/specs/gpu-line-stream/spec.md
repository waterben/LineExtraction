# gpu-line-stream Specification

## ADDED Requirements

### Requirement: A frame can come with the descriptors of its segments

Where the settings name an `LbdSpec`, the result of a frame SHALL hold a `CV_32FC1`
matrix with one row per segment, in the order of the segments. Each row SHALL equal,
value for value, what `SwitchedLbd` on the CPU gives with that spec for the segment and the Sobel
derivatives of the frame with the taps of the settings, in a build whose CPU code does
not fuse a multiplication and an addition. A frame without a segment SHALL give a
matrix with no row and the descriptor's number of columns. Without an `LbdSpec` the
matrix MUST be empty, and the segments MUST be the same with and without one. The
constructor MUST refuse a spec `SwitchedLbd` refuses, with `std::invalid_argument`.

#### Scenario: The descriptors of a frame

- **WHEN** frames of several sizes go through a stream with descriptors, on the CPU or
  on a device
- **THEN** each has the segments of a stream without descriptors and, per segment, the
  row `SwitchedLbd` gives for it from the frame's Sobel derivatives

#### Scenario: A frame without a segment

- **WHEN** a frame of one gray level is pushed to a stream with nine bands
- **THEN** its result has no segment and a matrix of 0 rows and 72 columns

#### Scenario: No descriptors asked for

- **WHEN** the settings name no `LbdSpec`
- **THEN** the matrix of every result is empty, with no columns

### Requirement: The descriptors are computed where the frame is

A frame detected on a CUDA device SHALL be described on that device from the segments
and the gradient the detection left there, without uploading either. A frame detected
on the CPU SHALL be described by `SwitchedLbd` with the stream's policy. The result
MUST name the backend of the descriptors and the reason apart from those of the
detection. Where the device fails in either stage, the frame MUST be detected on the
CPU with the error in the reason and still have its descriptors.

#### Scenario: Both stages on the device

- **WHEN** the policy chooses CUDA for a frame and the device works
- **THEN** both backends of the result are CUDA

#### Scenario: The device fails

- **WHEN** the policy chooses CUDA and the device raises an error
- **THEN** the frame has the CPU's segments and their descriptors, and the reasons name
  the error

## MODIFIED Requirements

### Requirement: The stream is available from Python

`le_gpu.LineStream` SHALL take the settings and a `BackendPolicy`, push
two-dimensional `uint8` arrays and pop results with the frame number, the segments
as `le_geometry.LineSegment`, the backend, the reason and the milliseconds. With
`descriptors=(bands, band_width)` a result SHALL also hold a `float32` array of one row
per segment and the backend that computed it; without, both SHALL be `None`. It
SHALL release the interpreter lock while it waits. Another array MUST be refused
with `ValueError`.

#### Scenario: Python streams on the CPU

- **WHEN** Python pushes a drawn rectangle with mode `cpu` and pops it
- **THEN** it reads the four sides as segments, and `backend` is `cpu`

#### Scenario: Python reads the descriptors

- **WHEN** Python pushes a drawn rectangle to a stream with `descriptors=(9, 7)`
- **THEN** the result's array has four rows of 72 values, those of `SwitchedLbd`
