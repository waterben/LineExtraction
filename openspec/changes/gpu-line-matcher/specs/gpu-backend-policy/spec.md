# gpu-backend-policy

## ADDED Requirements

### Requirement: An operation can have a default threshold of its own

A piece of work SHALL be able to name a default threshold for its operation. In mode
`auto` that value MUST be the threshold where no calibration holds the operation and the
policy's `min_pixels` is the library's default of 76 800. A calibration and a changed
`min_pixels` MUST both take precedence over it.

#### Scenario: The operation's default holds without other settings

- **WHEN** the mode is `auto`, a device is usable, no calibration is loaded, `min_pixels`
  is unchanged and the work names the threshold 1 000 000
- **THEN** 999 999 pairs choose the CPU and 1 000 000 choose CUDA

#### Scenario: A changed min_pixels replaces it

- **WHEN** the same work is asked for with `min_pixels` 500
- **THEN** 500 pairs choose CUDA

#### Scenario: A calibration replaces it

- **WHEN** a calibration gives the operation the crossover 2 000 000
- **THEN** 1 000 000 pairs choose the CPU
