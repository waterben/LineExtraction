## ADDED Requirements

### Requirement: What a tool shows is drawn
The front end SHALL draw the tables, plots and pictures of a tool with the
tool's controls and its marks over the image, for runs from the page and for
those a script has made of the session, and SHALL take them away when the
session no longer keeps them.

#### Scenario: A tool shows one result of each kind
- **WHEN** a person runs a tool that returns a table, a plot, a picture and marks
- **THEN** the three are drawn with its controls and the marks over the image

#### Scenario: The lines change
- **WHEN** the lines change after such a run
- **THEN** its results and its marks are gone

#### Scenario: A script runs the tool
- **WHEN** a script runs a tool on the session an open view shows
- **THEN** the view draws what the tool shows

### Requirement: A following tool runs by itself
After a person has run a tool that follows the selection, the front end SHALL
run it again whenever the selection or the lines change, until the person stops
it, and SHALL show what it refuses beside its controls.

#### Scenario: Another line is selected
- **WHEN** a following tool runs and another line is selected
- **THEN** what it shows belongs to that line

#### Scenario: It is stopped
- **WHEN** a person stops it and selects another line
- **THEN** it shows nothing
