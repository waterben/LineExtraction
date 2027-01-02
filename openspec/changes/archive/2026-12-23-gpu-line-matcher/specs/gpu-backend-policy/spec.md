# gpu-backend-policy

## ADDED Requirements

### Requirement: An operation can have a default threshold of its own

`default_min_pixels` SHALL give the default threshold of an operation by its name: a
measured value for the line filters and the line matchers, and the library's default of
76 800 for every other. In mode `auto` that value MUST be the threshold where no calibration holds the operation and the
policy's `min_pixels` is that library default. A calibration and a changed
`min_pixels` MUST both take precedence over it.

#### Scenario: The operation's default holds without other settings

- **WHEN** the mode is `auto`, a device is usable, no calibration is loaded and
  `min_pixels` is unchanged
- **THEN** `filter.stereo` with one pair fewer than its default threshold chooses the CPU,
  and with as many pairs as that CUDA

#### Scenario: A changed min_pixels replaces it

- **WHEN** the same work is asked for with `min_pixels` 500
- **THEN** 500 pairs choose CUDA

#### Scenario: A calibration replaces it

- **WHEN** a calibration gives the operation a crossover of twice its default threshold
- **THEN** as many pairs as the default threshold choose the CPU

## MODIFIED Requirements

### Requirement: A calibration replaces the default threshold

A `Calibration` SHALL hold, per operation name, timed samples (pixel count, CPU
milliseconds, GPU milliseconds) and the crossover found in them, for one named
device. The crossover SHALL be the smallest sampled pixel count from which the
GPU time is at most 95 % of the CPU time at that count and at every larger
sampled count, and `never` when that does not hold at the largest count. In
mode `auto`, the threshold of an operation MUST be the crossover of a loaded
calibration for the current device when it has one for that operation, and
otherwise `min_pixels`, or the operation's own default threshold where
`min_pixels` is the library's default.

#### Scenario: The crossover is the start of the last GPU win

- **WHEN** the samples are 150 000 px (CPU 0.1 ms, GPU 0.4 ms), 1 000 000 px
  (CPU 1.0 ms, GPU 0.9 ms), 2 073 600 px (CPU 1.5 ms, GPU 2.0 ms) and
  8 294 400 px (CPU 9.0 ms, GPU 4.0 ms)
- **THEN** the crossover is 8 294 400 px

#### Scenario: A GPU that never wins has no crossover

- **WHEN** the GPU is slower than the CPU at the largest sampled count
- **THEN** the crossover is `never`, and `auto` chooses the CPU for any pixel
  count whose input is on the CPU

#### Scenario: A calibrated operation overrides min_pixels

- **WHEN** the calibration for `gradient.sobel.3` has the crossover 1 000 000
  and `min_pixels` is 4 000 000
- **THEN** `auto` chooses CUDA for 1 500 000 pixels of `gradient.sobel.3` and the
  CPU for 1 500 000 pixels of an operation the calibration does not name
