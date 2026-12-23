## MODIFIED Requirements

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
