# gpu-edge-source Specification

## Purpose
Defines an edge source that follows the backend policy of `libs/gpu`, the
equality of its GPU path with the CPU edge source it replaces, and its use by the
line detectors.

## Requirements

### Requirement: The switched edge source follows the backend policy

`SwitchedEdgeSource::process` SHALL ask `choose_backend` with the operation name
`edges.<derivative>.<kernel taps>`, to which a Laplace source adds
`.<Laplacian>.<kernel taps>`, the pixel count of the image and an input
that is not on the GPU, and SHALL run the CPU edge source it derives from when
the choice is the CPU, and the device path when it is CUDA. It MUST report the
backend of the last `process` and the reason of the choice. The policy MUST be
settable after construction, since a detector constructs its edge source.

#### Scenario: The CPU mode runs the CPU source

- **WHEN** the policy's mode is `cpu` and an image is processed
- **THEN** the source reports the CPU as its backend and gives the results of the
  CPU edge source

#### Scenario: A build without CUDA runs on the CPU in every mode

- **WHEN** the build has no CUDA, the context claims a usable device and the mode
  is `cuda`
- **THEN** the source runs on the CPU and says that the build has no CUDA edge
  source

#### Scenario: A device error falls back to the CPU

- **WHEN** the device fails while processing an image
- **THEN** the image runs on the CPU, the reason names the failure and no result
  of the device is returned

#### Scenario: The operation of a Laplace source names both filters

- **WHEN** the calibration has a row for `edges.sobel.3.laplace.3` only and a source
  with a Sobel of 3 taps and `LaplaceSimple` processes an image in mode `auto`
- **THEN** the choice follows that row

### Requirement: The device results equal the CPU results

On the device, `gx`, `gy`, the magnitude, the direction, the direction map, the
seeds with their order, and the maximum magnitude SHALL equal those of the CPU
edge source with the same options, for the 8-direction and the 4-direction
suppression. That includes derivatives that saturate at a limit of `short`, whose
magnitude stops at `INT_MAX`, and an `nms_border` below 1, which acts as 1.

#### Scenario: Every result matches the CPU source

- **WHEN** a device is usable, the mode is `cuda` and test images are processed
  with Sobel kernels of 3 to 7 taps, Scharr, both suppressions, borders of -1, 0, 1 and
  3 and several thresholds
- **THEN** every result is equal to the CPU source's

#### Scenario: A diagonal edge whose derivatives saturate

- **WHEN** a white square on its corner on black is processed with a Gaussian
  derivative whose response to a full step exceeds the range of `short`
- **THEN** every result is equal to the CPU source's, and each of the four edges has
  edge pixels

#### Scenario: A diagonal edge of a scaled Sobel

- **WHEN** the same square is processed with a Sobel of 7 taps, whose scaled weights
  have fractions
- **THEN** every result is equal to the CPU source's, and each of the four edges has
  edge pixels

### Requirement: The line detectors run on the switched edge source unchanged

`LsdEL`, `LsdEP`, `LsdHoughP` and `LsdHough`, which is `LsdLd` over `LdHough`,
SHALL accept `SwitchedEdgeSource` as their edge source type without a change to their code,
and SHALL find the same line segments with it as with the CPU source it derives
from, on either backend.

#### Scenario: Each detector finds the CPU's segments

- **WHEN** an image with lines is processed by each detector once with its default
  edge source and once with the switched one
- **THEN** both find the same, nonzero number of segments with equal end points

### Requirement: Hysteresis on the device equals the CPU's

After an image on the device, `SwitchedEdgeSource::hysteresis` and
`hysteresis_binary` SHALL link on the device, also when called through
`EdgeSourceI`, and SHALL equal the results of `lsfm::hysteresis` and
`lsfm::hysteresis_binary` for the source's direction map and seeds. On both backends
both maps link the same pixels: the seeds, and every pixel of direction 0 or more
that is connected to one. The binary map holds 1 there, the other the direction
map's value, which is -2 at a seed whose crossing a later one replaced.
`hysteresis_edgels` SHALL give the CPU's indices in the CPU's order.

#### Scenario: A long weak edge is linked to its one seed

- **WHEN** a weak edge winds through the image and is strong at one end only
- **THEN** the map of `hysteresis` contains the whole edge, and both maps equal the
  CPU's

#### Scenario: A weak edge without a seed is dropped

- **WHEN** an edge has no pixel above the upper threshold
- **THEN** neither map contains it

#### Scenario: The binary map follows direction 0

- **WHEN** a linked edge of a gradient source has pixels of direction 0 that are not
  seeds
- **THEN** `hysteresis_binary` is 1 exactly where `hysteresis` holds a direction

### Requirement: An Otsu threshold and the maximum magnitude without a download

`SwitchedEdgeSource::threshold` SHALL give the value of
`estimator.process(magnitude())` for a `ThresholdOtsu` on `int`, and
`magnitudeMax` the CPU source's maximum. After an image on the device both SHALL be
computed from the device's magnitude, except a histogram of more than 4096 bins,
or one whose bin scale is not positive and finite, which the CPU counts.

#### Scenario: The threshold matches the estimator's

- **WHEN** an estimator with 256 or 512 bins, in `float` or `double`, over the
  image's maximum or a smaller range is applied
- **THEN** the threshold equals the one the estimator finds in the CPU's magnitude

### Requirement: A failing device does not fail what follows an image

When the device fails in `hysteresis`, `hysteresis_binary`, `threshold` or
`magnitudeMax`, the CPU SHALL compute the result from the host's data, or from the
magnitude if it can still be downloaded, and the context's warner SHALL report the
failure once.

#### Scenario: Results after the policy dropped the device

- **WHEN** an image was processed on the device and another policy is set
- **THEN** all four still give the last image's results

### Requirement: Zero crossings of a Laplacian on the device equal the CPU's

`SwitchedEdgeSource` SHALL accept an `EdgeSourceLAPLACE` of `LaplaceSimple`, `LoG` or
`LaplaceCV` from `uchar` to `short`, of a gradient it accepts, and of `ZeroCrossing`
with `FastZC` for 8 or 4 directions. On the device the Laplacian, the direction map
with its -1 and -2, the seeds with their order and repetitions, and the results
of the gradient, the linking, `threshold` and `magnitudeMax` SHALL equal those of
the CPU source with the same options, with `es_dir_ops` 0 and 1. An `nms_border`
below 1 acts as 1, and with `es_dir_ops` 0 at least 2 pixels below and to the right
are not searched, as on the CPU. A response that only touches zero between two values
of the same sign is no crossing, and the step of a crossing is taken in full where it
is larger than a `short` holds.

#### Scenario: Every result matches the CPU source

- **WHEN** a device is usable, the mode is `cuda` and test images are processed with
  each Laplacian, both numbers of directions, `es_dir_ops` 0 and 1, borders of -1 to
  3 and several thresholds
- **THEN** every result is equal to the CPU source's

#### Scenario: Crossings that depend on each other across the whole image

- **WHEN** the image is a checkerboard of single pixels, where every pixel has a
  crossing with its right neighbor
- **THEN** the direction map and the seeds equal the CPU source's

#### Scenario: A line detector on the switched Laplace source

- **WHEN** `LsdEL` processes an image with lines once with the CPU's Laplace source
  and once with the switched one
- **THEN** both find the same, nonzero number of segments with equal end points

#### Scenario: Zeros in the Laplacian

- **WHEN** an image has a Laplacian with single zeros and pairs of zeros, between
  values of opposite signs and of the same sign
- **THEN** the direction map and the seeds equal the CPU source's

#### Scenario: A step beyond the range of the response

- **WHEN** two neighbors have saturated responses of opposite signs
- **THEN** the direction map and the seeds equal the CPU source's

### Requirement: The Laplace edge source gives access to its filter

`EdgeSourceLAPLACE` SHALL give access to its Laplacian filter, and every
constructor SHALL register `es_dir_ops` and the filter's options. `LaplaceSimple`,
`LoG` and `LaplaceCV` SHALL give the kernel they correlate the image with.

#### Scenario: A source without options has them registered

- **WHEN** an `EdgeSourceLAPLACE` is constructed without arguments
- **THEN** `es_dir_ops` can be set through the options and takes effect

#### Scenario: The kernel gives the filter's response

- **WHEN** an image is correlated with the kernel of a `LaplaceCV` of 1 to 9 taps
- **THEN** the result equals the filter's

### Requirement: The calibration times the edge sources

The calibration command SHALL time the switched edge sources of a 3x3 Sobel, a
Scharr and a `LaplaceSimple` with a 3x3 Sobel on both backends at each image size,
and write them as the operations the sources ask the policy about: `edges.sobel.3`,
`edges.scharr.3` and `edges.sobel.3.laplace.3`. A timed pass SHALL hold the upload,
the edges, and the download of the direction map, the seeds and the squared
magnitude. A pass that did not run on the device MUST NOT be recorded as a GPU time.

#### Scenario: The command writes the operations the sources ask for

- **WHEN** `lsfm_gpu_calibrate` runs on a machine with a device
- **THEN** the file holds the three operations, each named as `operation()` of the
  switched edge source of its kind

#### Scenario: A source the device cannot run is left out

- **WHEN** the GPU path of one edge source fails at one size
- **THEN** the command names the operation and the reason, writes the operations it
  could time, and returns 1

### Requirement: The switched edge sources are edge sources in Python

The Python module `le_gpu` SHALL expose the switched edge sources of the Sobel, the
Scharr and the Laplace kind as subclasses of `le_edge.EdgeSourceI`, with the policy,
the backend, the reason and the operation of the last image, and a function that adds
their timings to a calibration. Every array SHALL be a copy that later images do not
change. An image without a pixel inside `nms_border` MUST raise `ValueError`. `le_edge` SHALL offer its edge segment detectors for `int` magnitudes, and a
detector given a source whose magnitude has another type MUST raise `ValueError`.

#### Scenario: Edge segments from a switched source

- **WHEN** Python processes an image with `SwitchedEdgeSourceSobel` and passes the
  source to `le_edge.EsdLinking_i32`
- **THEN** it finds edge segments whose points are edge pixels of the direction map

#### Scenario: A detector for another magnitude type refuses the source

- **WHEN** the same source is passed to `le_edge.EsdLinking`, which reads `float`
  magnitudes
- **THEN** a `ValueError` is raised

### Requirement: What the device cannot do as the CPU does stays there

In every mode a switched gradient source SHALL run on the CPU, with a reason that names
the cause, when the derivative kernel has more taps than the GPU filters support, when
its largest response to an 8-bit image exceeds 2^24, up to which the filters' `float`
sums are exact, when its weights have fractions and a response can come so close to the
middle of two whole numbers that the two backends could round it differently, when the
image is a region of a larger one or not larger than the kernel's reach, when it is not
`CV_8UC1`, when `es_use_dir` is set, and when `nms_border` leaves no pixel to suppress.

#### Scenario: A response that is not exact in float stays on the CPU

- **WHEN** the derivative is a Gaussian whose scale lets its response exceed 2^24 and
  the mode is `cuda`
- **THEN** the source runs on the CPU and the reason names the response

#### Scenario: A response the backends could round differently stays on the CPU

- **WHEN** the derivative is a Sobel of 9 taps or more, scaled to fit `short`, and the
  mode is `cuda`
- **THEN** the source runs on the CPU and the reason names the rounding

#### Scenario: Suppression from the direction image stays on the CPU

- **WHEN** `es_use_dir` is set and the mode is `cuda`
- **THEN** the source runs on the CPU and the reason names the option

#### Scenario: Options changed between two images apply to the next one

- **WHEN** the thresholds or the kernel size are changed through the options after
  an image was processed
- **THEN** the next image is processed with the new values

### Requirement: What the device cannot do as the CPU does for a Laplacian stays there

In every mode a switched Laplace source SHALL run on the CPU, with a reason that
names the cause, for the images and gradient kernels the gradient source leaves to
the CPU, when the Laplacian's kernel is larger than 11x11, or 7x7 on a CPU without
SSE3, reaches beyond the image or can give a response above 2^24, when `es_dir_ops`
is 2, and when `nms_border` leaves no pixel to search.

#### Scenario: A zero crossing along the direction image stays on the CPU

- **WHEN** `es_dir_ops` is 2 and the mode is `cuda`
- **THEN** the source runs on the CPU and the reason names the option

#### Scenario: A derivative that is not exact in float stays on the CPU

- **WHEN** the gradient is a Sobel of 9 taps and the mode is `cuda`
- **THEN** the source runs on the CPU and the reason names the rounding

#### Scenario: A large Laplacian stays on the CPU

- **WHEN** the Laplacian is a `LoG` of 13 taps and the mode is `cuda`
- **THEN** the source runs on the CPU and the reason names the size
