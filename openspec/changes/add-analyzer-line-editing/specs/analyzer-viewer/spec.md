# Spec Delta

## ADDED Requirements

### Requirement: A selected line is edited
The front end SHALL offer for the selected line a shift, a rotation and a move
of each end, as sliders and numbers, SHALL show the moved line and its profile
while they change, and SHALL make the move a step on Keep or when another line
is selected, and drop it on Reset. It SHALL let a person drag an end of the
selected line or the line itself in the image; a press elsewhere SHALL still
pan or select.

#### Scenario: A line is shifted by the slider
- **WHEN** a person selects a line, moves the shift slider and presses Keep
- **THEN** the table shows the new end points and a step is listed

#### Scenario: A move that is not kept is undone
- **WHEN** a person moves a slider and presses Undo
- **THEN** the line is where it was and the steps before are kept

#### Scenario: A move is reset
- **WHEN** a person moves a slider and presses Reset
- **THEN** the line is where it was and no step is added

#### Scenario: An end is dragged
- **WHEN** a person drags an end point of the selected line to another pixel
- **THEN** the line ends there, the other end stays, and a step is listed

### Requirement: Steps are undone and results saved
The front end SHALL list the steps and offer Undo, SHALL offer flip normals and
flip direction, SHALL save the current lines as a CSV file with the columns
`x1,y1,x2,y2,normal_x,normal_y`, and SHALL show the session's script.

#### Scenario: A step is undone
- **WHEN** a person presses Undo after a flip
- **THEN** the lines and the list are as before the flip

#### Scenario: The lines are saved
- **WHEN** a person saves the lines
- **THEN** the file holds one row per current line under the header

### Requirement: A tool is run from the front end
The front end SHALL show each added tool with a control for each of its values
and a button that runs it, and SHALL say how to add one where there is none.

#### Scenario: An added tool is run
- **WHEN** a session has a tool with a number and a person sets it and runs it
- **THEN** the lines shown are the tool's result and a step is listed

#### Scenario: A tool is refused
- **WHEN** a tool fails or refuses a value
- **THEN** the page shows the message and keeps the lines
