# gpu-matcher Specification

## Purpose
Brute-force matching of line descriptors on the CPU or on a CUDA device: how the
matcher follows the backend policy, how its device matches relate to the CPU's,
how its crossover is measured, and its Python binding.

## Requirements

### Requirement: The switched matcher follows the backend policy

`SwitchedMatcher::match` SHALL ask `choose_backend` with the operation name
`match.l2.<descriptor size>`, the number of query and candidate pairs after the
masks, and an input that is not on the GPU, and SHALL match on the backend it
returns. It MUST report the backend it ran last and the reason of the choice.
It SHALL run on the CPU in every mode where the masks and sizes leave no pair to
compare, where every candidate is asked for (`k` = 0), where the device fails,
and where the device finds fewer candidates than asked for because a distance is
not a finite number.

#### Scenario: The CPU mode matches on the CPU

- **WHEN** the policy's mode is `cpu`
- **THEN** the matcher runs on the CPU and reports the CPU as its backend

#### Scenario: A build without CUDA runs on the CPU in every mode

- **WHEN** the build has no CUDA and the mode is `cuda` or `auto`
- **THEN** the matcher runs on the CPU and gives the CPU matcher's result

#### Scenario: There is no pair to compare

- **WHEN** a descriptor set is empty or wholly masked and the mode is `cuda`
- **THEN** the result has no match, and the matcher reports the CPU with a reason
  of its own

#### Scenario: Every candidate is asked for

- **WHEN** `k` is 0 and the mode is `cuda`
- **THEN** the matcher runs on the CPU and the reason says why

#### Scenario: The device fails

- **WHEN** the policy chooses CUDA and the device raises an error
- **THEN** the call returns the CPU matcher's result, reports the CPU and gives
  the error in the reason

#### Scenario: A query the device cannot rank

- **WHEN** a query descriptor holds a NaN and the mode is `cuda`
- **THEN** the call returns as many matches as the CPU matcher and reports the CPU

### Requirement: The CPU path is the CPU matcher

On the CPU the matcher SHALL return what `FmBruteForce<float, FdMat<float>>`
returns for the same descriptors, `k`, maximum distance and masks. Inputs that
are not single-channel `float` matrices with equal numbers of columns MUST be
refused with `std::invalid_argument`. An empty query or candidate set SHALL give
a result with no match.

#### Scenario: Neighbors, maximum distance and masks

- **WHEN** descriptors are matched on the CPU with `k`, a maximum distance and
  masks
- **THEN** the matches, their order and the per-query boundaries equal those of
  `FmBruteForce`

#### Scenario: Bad input is refused

- **WHEN** the two sets have different numbers of columns or are not `float`
- **THEN** the call throws `std::invalid_argument`

### Requirement: The GPU matches equal the CPU matches

On a CUDA device the matcher SHALL return, per query, as many matches as the CPU
path, at distances equal to the CPU path's within a relative 1e-4. Where two
candidate distances differ by more than that, the matched candidate MUST be the
CPU path's. A candidate whose distance is within 1e-4 of the maximum distance
may be kept on one path and dropped on the other.

#### Scenario: Device and CPU agree

- **WHEN** random descriptors of thousands of rows are matched on a device and
  on the CPU
- **THEN** every query has the same number of matches with the same distances
  within the tolerance, and the same candidates where the distances are distinct

#### Scenario: No device

- **WHEN** a device test runs on a machine without a CUDA device
- **THEN** it is skipped

### Requirement: The calibration command measures matching

`lsfm_gpu_calibrate` SHALL time matching on the CPU and the GPU, copies
included, at its descriptor counts and write one operation `match.l2.<size>`
whose sizes are numbers of descriptor pairs into the calibration file it writes.

#### Scenario: The file holds the matching crossover

- **WHEN** the command runs on a usable device
- **THEN** the written calibration holds `match.l2.72` next to the gradients

### Requirement: The switched matcher is available from Python

`le_gpu.SwitchedMatcher` SHALL match two `float32` arrays and return the query
indices, the candidate indices and the distances as arrays, with the backend and
the reason of the last call.

#### Scenario: Python matches on the CPU

- **WHEN** Python matches two arrays with mode `cpu`
- **THEN** the returned indices and distances are the nearest neighbors by L2
