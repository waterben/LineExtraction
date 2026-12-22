# gpu-edge-source Specification

## Purpose
Defines an edge source that follows the backend policy of `libs/gpu`, the
equality of its GPU path with the CPU edge source it replaces, and its use by the
line detectors.

## Requirements

### Requirement: The switched edge source follows the backend policy

`SwitchedEdgeSource::process` SHALL ask `choose_backend` with the operation name
`edges.<derivative>.<kernel taps>`, the pixel count of the image and an input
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

### Requirement: What the device cannot do equally stays on the CPU

In every mode the source SHALL run on the CPU, with a reason that names the
cause, when the derivative kernel has more taps than the GPU filters support,
when its largest response to an 8-bit image exceeds 27 145, when the image is a
region of a larger one or not larger than the kernel's reach, when it is not
`CV_8UC1`, when `es_use_dir` is set, and when `nms_border` is below 1 or leaves
no pixel to suppress.

#### Scenario: A response the NMS would overflow on stays on the CPU

- **WHEN** the derivative is a Sobel of 7 taps and the mode is `cuda`
- **THEN** the source runs on the CPU and the reason names the response

#### Scenario: Suppression from the direction image stays on the CPU

- **WHEN** `es_use_dir` is set and the mode is `cuda`
- **THEN** the source runs on the CPU and the reason names the option

#### Scenario: Options changed between two images apply to the next one

- **WHEN** the thresholds or the kernel size are changed through the options after
  an image was processed
- **THEN** the next image is processed with the new values

### Requirement: The device results equal the CPU results

On the device, `gx`, `gy`, the magnitude, the direction, the direction map, the
seeds with their order, and the maximum magnitude SHALL equal those of the CPU
edge source with the same options, for the 8-direction and the 4-direction
suppression.

#### Scenario: Every result matches the CPU source

- **WHEN** a device is usable, the mode is `cuda` and test images are processed
  with Sobel kernels of 3 and 5 taps, Scharr, both suppressions, borders of 1 and
  3 and several thresholds
- **THEN** every result is equal to the CPU source's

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
`lsfm::hysteresis_binary` for the source's direction map and seeds.
`hysteresis_binary` therefore stops at an edge pixel of direction 0 that is not a
seed, on both backends. `hysteresis_edgels` SHALL give the CPU's indices in the
CPU's order.

#### Scenario: A long weak edge is linked to its one seed

- **WHEN** a weak edge winds through the image and is strong at one end only
- **THEN** the map of `hysteresis` contains the whole edge, and both maps equal the
  CPU's

#### Scenario: A weak edge without a seed is dropped

- **WHEN** an edge has no pixel above the upper threshold
- **THEN** neither map contains it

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
