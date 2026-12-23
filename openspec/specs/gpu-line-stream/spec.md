# gpu-line-stream Specification

## Purpose
Defines the detection of line segments in the frames of a camera or a video, in the
background: the order of the results, how many frames are in flight, how it agrees
with `LsdChains`, how the upload runs beside the detection, which input it refuses,
and how Python uses it.

## Requirements

### Requirement: Frames are detected in the background and come back in order

`LineStream::push` SHALL copy a frame, hand it to a worker thread and return
without waiting for its detection. `LineStream::pop` SHALL wait for the oldest
frame that was taken and not popped, and return its segments, its number, the
backend that ran with the reason, and the time from `push` to the segments; with
no such frame it SHALL return nothing at once. `ready` SHALL say whether `pop` would
return a frame without waiting. Frames are numbered from 0 in the
order they were taken. Any thread MAY push or pop.

#### Scenario: Frames come back in order

- **WHEN** frames with different content are pushed and popped
- **THEN** the results have ascending numbers and each holds its own frame's segments

#### Scenario: The caller reuses its image

- **WHEN** the caller overwrites the image right after `push`
- **THEN** the result holds the segments of the frame as it was pushed

#### Scenario: Nothing to pop

- **WHEN** every frame taken was popped
- **THEN** `pop` returns nothing and does not wait

#### Scenario: The stream ends early

- **WHEN** the stream is destroyed with frames not popped
- **THEN** it ends after the frame in work and drops the others

### Requirement: The frames in flight are bounded

A stream SHALL hold at most `depth` frames from `push` to `pop`, 2 by default and
at least 1. Where all are taken `push` MUST return false and take nothing, and the
next frame number MUST NOT change.

#### Scenario: The stream is full

- **WHEN** `depth` frames were pushed, none popped, and another one is pushed
- **THEN** `push` returns false, and after one `pop` it takes a frame again

### Requirement: A frame gives the segments of `LsdChains`

For a frame that is not a region of a larger image the stream SHALL choose the
backend as `LsdChains` does, with the operation `lsd.chains` and the number of
pixels, and give the segments `LsdChains` gives with the same settings on that
backend. Its settings SHALL have the names, defaults and limits of
`LsdChains`. A region of a larger image SHALL be detected as an image of its own.
Where the device fails, the frame MUST be detected on the CPU with the error in
the reason, and the frames after it MUST NOT be affected.

#### Scenario: A stream and the detector agree

- **WHEN** frames of several sizes go through a stream and through `LsdChains` on
  the same backend
- **THEN** both give the same segments

#### Scenario: The device fails

- **WHEN** the policy chooses CUDA and the device raises an error
- **THEN** each frame has the CPU's segments and the error in the reason

### Requirement: The upload overlaps the detection

On a CUDA device `push` SHALL start the upload from pinned memory without waiting
for the frame in work, and the buffers of a frame SHALL be reused while the frame
size stays the same.

#### Scenario: Uploads during detection change no result

- **WHEN** a device stream of depth 3 is kept full over many frames
- **THEN** every frame has the segments `LsdChains` finds in it

### Requirement: Bad input is refused when it is given

The constructor MUST refuse a setting `LsdChains` refuses, an upper threshold
below the lower one and a depth below 1, and `push` an image `LsdChains::detect`
refuses, each with `std::invalid_argument`. A refused frame MUST NOT be taken. An
error of the worker that is no device error SHALL be thrown by the `pop` of its
frame.

#### Scenario: A color image

- **WHEN** a color image is pushed between two gray ones
- **THEN** `push` throws, and the two gray frames come back as numbers 0 and 1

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
