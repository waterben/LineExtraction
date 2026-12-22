# Spec delta

## ADDED Requirements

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
