# gpu-frequency-filters Specification

## Purpose
Defines the Log-Gabor quadrature filter and the phase congruency operators that
follow the backend policy of `libs/gpu`, the bounds within which their GPU path
agrees with the CPU classes, their calibration and their Python binding.

## Requirements

### Requirement: The GPU results agree with the CPU results

For the same parameters and image, the GPU path SHALL use the filters of the CPU
operator, the same DFT size and the same replicated padding. The even and the
two odd responses MUST equal the CPU's within 1e-3 of the largest absolute value
of that CPU result. The energy MUST agree within the same bound. The
direction MUST agree within 1e-2 radians modulo a full turn where the CPU's odd
magnitude is above a tenth of its largest value, and the phase where the CPU's
energy is. The phase congruency MUST agree
within 1e-2 in at least 99 percent of the pixels. For noise method
-2 this last bound holds where the amplitudes of both paths have the same fullest
histogram bin; where rounding picks another bin of almost equal count, the noise
threshold differs by the distance between the two.

#### Scenario: Every result on the device matches the CPU

- **WHEN** an image is processed on the GPU and on the CPU with the same
  parameters
- **THEN** the results agree within the bounds above

#### Scenario: A change of image size

- **WHEN** images of different sizes are processed one after the other
- **THEN** each result matches the CPU result for that image

#### Scenario: A result outlives the next image

- **WHEN** a result is read and another image is processed
- **THEN** the result read before is unchanged on the GPU path

#### Scenario: Two odd sides of the DFT size

- **WHEN** both sides of an image's DFT size are odd
- **THEN** every result of both kinds is finite and agrees within the bounds above

### Requirement: The calibration covers the frequency operators

`lsfm_gpu_calibrate` SHALL time each default frequency operator on the CPU and on
the GPU, copies and result downloads included, and write one crossover per
operation name into the calibration file beside the gradients'.

#### Scenario: The written file names each frequency operation

- **WHEN** the command succeeds on a machine with a device
- **THEN** the file holds an entry for `frequency.quadrature_lgf.1`,
  `frequency.pc_lgf.4` and `frequency.pc_sqf.4`

#### Scenario: An operator the device cannot run

- **WHEN** the GPU path of one frequency operator cannot run at one of the sizes
- **THEN** the command names it with the reason, writes the operations it could
  time, and exits with an error

#### Scenario: No device

- **WHEN** there is no usable device
- **THEN** nothing is timed and no file is written

### Requirement: The switched frequency operators are available from Python

`le_gpu` SHALL expose both operators. `process` MUST accept a two-dimensional
`uint8` array, and every result read back MUST be an array that a later
`process` does not change.

#### Scenario: CPU mode from Python

- **WHEN** an image is processed from Python in mode `cpu`
- **THEN** the results are `float32` arrays of the image's size and the backend
  reads `cpu`

#### Scenario: Bad input

- **WHEN** the array is not two-dimensional `uint8` or the kind is unknown
- **THEN** a `ValueError` or `TypeError` is raised

#### Scenario: The Rayleigh noise estimate from Python

- **WHEN** `SwitchedPhaseCongruency` is created with `noise_method=-2`
- **THEN** it processes images and reads `noise_method` back as -2

### Requirement: The switched frequency operators ask the backend policy

`SwitchedQuadratureLgf::process` and `SwitchedPhaseCongruency::process` SHALL ask
`choose_backend` with the operation name `frequency.<kind>.<number of scales>`,
the pixel count of the image and an input that is not on the GPU, and SHALL run
the CPU operator when it returns the CPU and the GPU path when it returns CUDA.
They MUST report the backend they ran last and the reason of the choice.

#### Scenario: The CPU mode is the CPU operator

- **WHEN** the policy's mode is `cpu` and an image is processed
- **THEN** every result equals the result of the CPU class with the same
  parameters

#### Scenario: A build without CUDA runs on the CPU in every mode

- **WHEN** the build has no CUDA and the mode is `cuda` or `auto`
- **THEN** the operator runs on the CPU and reports the CPU

#### Scenario: A bank of fewer than two scales stays on the CPU

- **WHEN** a phase congruency operator has fewer than two scales and the mode is
  `cuda`
- **THEN** it runs on the CPU and the reason names the number of scales

#### Scenario: A region of a larger image

- **WHEN** the image is a region of a larger one and the mode is `cuda`
- **THEN** the results are those of the region alone, as the CPU operator gives
  them

#### Scenario: A device error falls back to the CPU

- **WHEN** the device fails while processing an image
- **THEN** the image runs on the CPU, the reason names the failure and no
  half-written result is returned

#### Scenario: A bad image is refused

- **WHEN** the image is empty or not `CV_8UC1`
- **THEN** `process` throws `std::invalid_argument`

### Requirement: The noise threshold of phase congruency is the CPU operators'

`SwitchedPhaseCongruency` SHALL take the noise methods of `PCLgf` and `PCSqf`: -1,
the median of the amplitude of the first scale, -2, its Rayleigh mode, and a fixed
threshold of at least 0. On both backends the threshold MUST come from the
functions the CPU classes use.

#### Scenario: The Rayleigh noise estimate

- **WHEN** a phase congruency operator is created with noise method -2 and an image
  is processed, a black one included
- **THEN** the noise threshold is computed from the Rayleigh mode of the amplitude
  of the first scale, and a black image has no phase congruency

#### Scenario: An unknown noise method is refused

- **WHEN** a phase congruency operator is created with a negative noise method other
  than -1 and -2, or one that is not finite
- **THEN** the constructor throws `std::invalid_argument`
