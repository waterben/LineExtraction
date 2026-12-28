## ADDED Requirements

### Requirement: Every detector of the session can be chosen
The front end SHALL offer every detector of the session, the added ones too, SHALL disable the presets and the profile of a detector that has none, and SHALL report a detector that needs a color image.

#### Scenario: A detector without presets
- **WHEN** a person chooses `LsdHough`
- **THEN** the lines are its lines, and the preset and profile controls are disabled

#### Scenario: A color detector on a gray image
- **WHEN** a person chooses `LsdEL RCMG` for a gray image
- **THEN** the page says that a color image is needed

### Requirement: A detector is tuned with profile sliders
The front end SHALL show sliders for detail, gap tolerance, minimum length and precision and the contrast and noise factors, SHALL set them from the image on request with the image's properties, SHALL apply them on request and detect again, and SHALL reset them.

#### Scenario: A profile is applied
- **WHEN** a person moves the detail slider and applies
- **THEN** the parameter controls show the new values and the lines are detected anew

#### Scenario: Auto from image
- **WHEN** a person asks for the profile of the image
- **THEN** the sliders and factors show the suggested values and no parameter changes until applied

### Requirement: How lines are drawn is chosen
The front end SHALL let a person choose the color of the lines, hide them, and show their normals with a chosen length and marks at their start and end. A hidden line SHALL NOT be picked or dragged in the image. The choices SHALL NOT start a detection.

#### Scenario: Lines are hidden
- **WHEN** a person hides the lines
- **THEN** the canvas shows the image without them and a click on it selects none

#### Scenario: Normals and marks
- **WHEN** a person turns on normals and marks
- **THEN** each line has a normal from its middle, a square at its start and an arrowhead at its end

#### Scenario: Another color
- **WHEN** a person chooses another line color
- **THEN** the lines are drawn in it

### Requirement: A grid can be drawn over the image
The front end SHALL draw on request a grid at round image coordinates over the image and under the lines.

#### Scenario: The grid follows the zoom
- **WHEN** a person turns on the grid and zooms in
- **THEN** the grid's lines stay at round image coordinates, with a finer step where there is room
