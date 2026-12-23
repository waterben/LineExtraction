# gpu-line-filters

## MODIFIED Requirements

### Requirement: The switched line filters follow the backend policy

`SwitchedStereoLineFilter::candidates` and `SwitchedMotionLineFilter::candidates`
SHALL ask `choose_backend` with the operation name `filter.stereo` or
`filter.motion`, the number of pairs (the product of the two line counts), a default
threshold of the filter's own and an input that is not on the GPU, and SHALL compute on
the backend it returns. They
MUST report the backend they ran last and the reason of the choice. They SHALL
run on the CPU in every mode where there is no pair and where the device fails.

#### Scenario: The CPU mode runs on the CPU

- **WHEN** the policy's mode is `cpu`
- **THEN** the pairs are chosen on the CPU and the CPU is reported

#### Scenario: A build without CUDA runs on the CPU in every mode

- **WHEN** the build has no CUDA and the mode is `cuda` or `auto`
- **THEN** the pairs are chosen on the CPU

#### Scenario: The pairs reach the threshold

- **WHEN** the mode is `auto`, a device is usable, no calibration holds the
  operation and the number of pairs reaches a `min_pixels` the caller set
- **THEN** the policy chooses CUDA, and one line fewer chooses the CPU

#### Scenario: Few lines stay on the CPU without a calibration

- **WHEN** the mode is `auto`, a device is usable, no calibration holds the operation,
  `min_pixels` is the default and there are 300 lines per side
- **THEN** the policy chooses the CPU

#### Scenario: There is no pair

- **WHEN** one of the two sets has no line and the mode is `cuda`
- **THEN** the call returns no pair and reports the CPU with a reason of its own

#### Scenario: The device fails

- **WHEN** the policy chooses CUDA and the device raises an error
- **THEN** the call returns the CPU's pairs, reports the CPU and gives the error
  in the reason
