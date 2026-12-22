## MODIFIED Requirements

### Requirement: Hysteresis on the device equals the CPU's

After an image on the device, `SwitchedEdgeSource::hysteresis` and
`hysteresis_binary` SHALL link on the device, also when called through
`EdgeSourceI`, and SHALL equal the results of `lsfm::hysteresis` and
`lsfm::hysteresis_binary` for the source's direction map and seeds. On both backends
both maps link the same pixels: the seeds, and every pixel of direction 0 or more
that is connected to one. The binary map holds 1 there, the other the direction
map's value, which is -2 at a seed whose crossing a later one replaced.
`hysteresis_edgels` SHALL give the CPU's indices in the CPU's order.

#### Scenario: A long weak edge is linked to its one seed

- **WHEN** a weak edge winds through the image and is strong at one end only
- **THEN** the map of `hysteresis` contains the whole edge, and both maps equal the
  CPU's

#### Scenario: A weak edge without a seed is dropped

- **WHEN** an edge has no pixel above the upper threshold
- **THEN** neither map contains it

#### Scenario: The binary map follows direction 0

- **WHEN** a linked edge of a gradient source has pixels of direction 0 that are not
  seeds
- **THEN** `hysteresis_binary` is 1 exactly where `hysteresis` holds a direction
