# Spec Delta

## ADDED Requirements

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
