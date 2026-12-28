## ADDED Requirements

### Requirement: Examples are loaded
The front end SHALL offer the example images by name and load a chosen one, with its ground truth where it has one. It SHALL NOT send a path.

#### Scenario: An example with ground truth
- **WHEN** a person chooses such an example
- **THEN** its image is detected and its ground truth is there to evaluate against

### Requirement: Scaling is chosen and parameters are reset
The front end SHALL let a person choose how a scaled image is resampled and set the detector's parameters back to those of a new detector.

#### Scenario: Another scaling
- **WHEN** a person chooses another interpolation of a scaled image
- **THEN** the image is prepared with it and detected again

#### Scenario: Parameters are reset
- **WHEN** a person resets the parameters after changing one
- **THEN** each control states the detector's own value

### Requirement: The table states a line's geometry
The front end SHALL let a person have the line table state each line's distance from the origin, normal and center in place of its ends.

#### Scenario: Geometry
- **WHEN** a person chooses the geometry columns
- **THEN** each row states distance, normal, center and length

### Requirement: The page explains its parts
The front end SHALL offer a help section that states what each part of the page does.

#### Scenario: Help is opened
- **WHEN** a person opens the help
- **THEN** each part is described
