## MODIFIED Requirements

### Requirement: Hysteresis on the device equals the CPU's

After an image on the device, `SwitchedEdgeSource::hysteresis` and
`hysteresis_binary` SHALL link on the device, also when called through
`EdgeSourceI`, and SHALL equal the results of `lsfm::hysteresis` and
`lsfm::hysteresis_binary` for the source's direction map and seeds. Both follow an
edge pixel of every direction, 0 included, so on both backends they keep the same
pixels. `hysteresis_edgels` SHALL give the CPU's indices in the CPU's order.

#### Scenario: A long weak edge is linked to its one seed

- **WHEN** a weak edge winds through the image and is strong at one end only
- **THEN** the map of `hysteresis` contains the whole edge, and both maps equal the
  CPU's

#### Scenario: A weak edge without a seed is dropped

- **WHEN** an edge has no pixel above the upper threshold
- **THEN** neither map contains it

#### Scenario: Both maps keep the same pixels

- **WHEN** a linked edge has pixels of direction 0 that are not seeds
- **THEN** `hysteresis_binary` is 1 exactly where `hysteresis` holds a direction
