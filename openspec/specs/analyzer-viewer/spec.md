# analyzer-viewer Specification

## Purpose
What a person can do in the Line Analyzer's web front end: load, detect,
tune and inspect.

## Requirements

### Requirement: An image and its lines are shown
The front end SHALL let a person load an image file from their machine and SHALL
show the prepared image with the detected lines drawn over it, with zoom and
pan.

#### Scenario: A loaded image shows its lines
- **WHEN** a person loads an image in a browser and detects
- **THEN** the canvas shows the image and the page states the number of lines,
  which equals the number the core detects with the same settings

### Requirement: A result is tuned in the front end
The front end SHALL offer the detectors, their parameters and presets and the
preprocessing values, and SHALL detect again after a change. It SHALL NOT have
more than one detection in flight, and SHALL send the latest settings when the
running one has answered.

#### Scenario: A changed parameter changes the result
- **WHEN** a person changes a parameter or applies a preset
- **THEN** the page shows the lines of the new settings

#### Scenario: Changes during a detection are collected
- **WHEN** several values change while one detection runs
- **THEN** one further detection is sent, with the last values

#### Scenario: A refused value is reported
- **WHEN** a person enters a value the core refuses
- **THEN** the page shows the core's message and the control shows the value
  still in use

### Requirement: A result is inspected
The front end SHALL show the image layers of the chosen detector, the value of
the shown layer under the pointer, a table of the lines and the profile across
a selected line. A line SHALL be selectable in the image and in the table, and
the table SHALL create rows only for the part in view.

#### Scenario: A line is selected in either place
- **WHEN** a person clicks a line in the image or its row in the table
- **THEN** that line is highlighted in both and its profile is drawn

#### Scenario: A large result keeps the table small
- **WHEN** a detection returns ten thousand lines
- **THEN** the table holds fewer than a hundred row elements and can be
  scrolled to the last line

#### Scenario: A layer is shown
- **WHEN** a person chooses the magnitude layer
- **THEN** the canvas shows it and the pointer reads the layer's value at the
  pixel under it

### Requirement: The shipped script is the compiled source
The repository's JavaScript of the front end SHALL be what the pinned compiler
produces from the TypeScript source, and a check SHALL fail when it is not.

#### Scenario: An edited output fails the check
- **WHEN** the compiled file differs from the compiler's output
- **THEN** the check exits with an error that names the file
