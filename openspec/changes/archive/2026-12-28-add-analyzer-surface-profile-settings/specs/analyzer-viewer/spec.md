## ADDED Requirements

### Requirement: The quality surface is computed and drawn as chosen
The front end SHALL let a person choose the surface's source, how it samples along a line, how it is drawn and what is drawn around it, and look at it from either side. Choices of drawing and of view SHALL NOT ask the session for anything.

#### Scenario: Another source and sampling
- **WHEN** a person chooses the detector's layer and a number of samples
- **THEN** the surface is that of the layer with that many samples along the line

#### Scenario: Another style
- **WHEN** a person chooses another style, frame or side
- **THEN** the surface is drawn so, and nothing is asked

### Requirement: The profile plot is drawn as chosen
The front end SHALL let a person hide the deviation of the profile across a line and hold its axis until it is fitted again.

#### Scenario: The deviation is hidden
- **WHEN** a person unticks `deviation`
- **THEN** the mean is drawn without it

#### Scenario: The axis is held
- **WHEN** a person unticks `auto fit`
- **THEN** the axis stays until **Fit** or `auto fit`
