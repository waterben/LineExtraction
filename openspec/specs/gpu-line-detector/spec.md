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

`LsdChains<FT>` SHALL derive from `LsdExt<FT>`, and so from `LsdBase<FT>`, and give
the segments through their interface. Its settings SHALL be the named values `nms_th_low`, `nms_th_high`,
`edge_min_pixels`, `edge_max_gap`, `split_error_distance`, `line_flags` and
`grad_kernel_size`, with `LsdCC`'s defaults 0.004, 0.012, 10, 0, 2, 0 and 3. A threshold
outside (0, 1], fewer than 2 pixels, a gap outside 0 to 32767, an error distance that
is negative or not finite, a flag other than `CC_CORNER_RULE` and a kernel of
other than 3, 5 or 7 taps MUST be refused with `std::invalid_argument` and leave the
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

#### Scenario: A flag of `LsdCC` the detector does not know

- **WHEN** `line_flags` is set to a value with another flag than `CC_CORNER_RULE`
- **THEN** `std::invalid_argument` is thrown and the flags stay as they were

### Requirement: The support of the segments is on the host

After `detect`, on either backend, `points()` SHALL give the pixels of the kept
chains, `segments()` the range of each chain, and `lineSupportSegments()` for each
line segment, in order, the range of points it was fitted to. `imageData` SHALL
give the Sobel derivatives `gx` and `gy` of the last image, copied from the device
only when asked for. A failed `detect` MUST leave no points, ranges or gradient of
an earlier image. `LineGraphBuilder` SHALL build the line graph of the detection
from the detector, and Python SHALL offer the same as `line_graph`.

#### Scenario: The line graph of a detection

- **WHEN** a rectangle is detected and `LineGraphBuilder` builds from the detector
- **THEN** every edge of the graph has its chain, and the four corners are junctions

#### Scenario: The device run and the CPU run have the same support

- **WHEN** an image is detected on the device and on the CPU
- **THEN** the points, the chains and the gradient are equal

### Requirement: A detection can leave its results on the device

`detectToDevice` SHALL find what `detect` finds and return a `DeviceLines` handle to
the gradient, the edge map, the points, the chains and the segments in device memory,
reading back nothing but single counters. The handle SHALL give them on the host when
asked, equal to those of `detect`. Its memory MUST NOT change while a copy of the
handle lives, also after further detections and after the detector is destroyed. The
results SHALL become ready on the stream of the call, and another stream SHALL be
able to wait for them. Without a device, or where the policy takes the CPU, the call
MUST throw `std::runtime_error`. The public header MUST name no CUDA type.

#### Scenario: The handle holds what a detection finds

- **WHEN** an image is detected with `detectToDevice` and with `detect`
- **THEN** the segments, points, ranges and gradient are equal

#### Scenario: A handle is kept across detections

- **WHEN** a handle is kept and further images are detected
- **THEN** the handle's results are those of its own image

#### Scenario: No device

- **WHEN** the mode is `cpu`
- **THEN** `detectToDevice` throws `std::runtime_error`

### Requirement: The device finds the segments of the CPU

On a CUDA device `detect` SHALL return as many segments as on the CPU, in the
same order, each with the same normal, distance and ends up to a tolerance for the
rounding of the fit, in a build whose CPU code does not fuse a multiplication and
an addition. This SHALL hold with a gap search and with the corner rule too.

#### Scenario: Device and CPU agree

- **WHEN** images of several sizes are detected on a device and on the CPU, one
  after the other with one detector, with several settings, some of them with a gap
  search and the corner rule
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

### Requirement: Chains are joined over gaps

With an `edge_max_gap` above 0, a pixel that no neighbor can follow SHALL step on in
its direction, for at most that many pixels, and claim the first pixel it finds ahead
that has the same direction and begins a chain: straight ahead or, failing that, one
turn to either side. The search MUST end at an edge pixel in its way and at the border
of the image. Of several claims on one pixel the one with the shortest gap SHALL be
kept, then one that goes straight on, then that of the first claimant in row-major
order. Joined chains SHALL count as one for the fewest pixels and the upper threshold.

#### Scenario: A gap as wide as allowed

- **WHEN** two pixels are missing in a straight edge
- **THEN** both parts are one chain with a largest gap of 2, and two chains with one of 1

#### Scenario: Something lies in the gap

- **WHEN** an edge pixel of another edge lies between the two parts
- **THEN** they stay two chains

#### Scenario: Two chains end before the same one

- **WHEN** the last pixels of two chains claim the same pixel
- **THEN** one of the two is joined, by the order of the rules and not by the order of
  the computation

### Requirement: The corner rule cuts chains where they turn sharply

With `CC_CORNER_RULE` in `line_flags`, a chain SHALL be cut where its direction changes
by more than one turn of 45 degrees within the next steps, so that no segment holds
points from both sides of the cut. A staircase and a bend of one turn MUST NOT be cut.

#### Scenario: A right angle

- **WHEN** a chain runs along two sides that meet at a right angle
- **THEN** it is cut once, and each segment has the points of one side

#### Scenario: A straight edge with steps

- **WHEN** a chain runs along an edge with a small slope
- **THEN** it is not cut
