# Spec Delta

## ADDED Requirements

### Requirement: A pair is reached by requests and followed
A request handler with a pair SHALL take a side, left or right, in every
request on one picture and SHALL answer requests that match, edit the matches,
set the calibration, reconstruct and export. A detection SHALL replace only a
waiting one of the same side. A server or widget that is handed a pair SHALL
tell of a change with the side it is about, or that it is about what lies
between the pictures.

#### Scenario: The right picture is detected
- **WHEN** a request to detect names the right side
- **THEN** the right session detects and the left one keeps its lines

#### Scenario: A script matches a served pair
- **WHEN** a script matches a pair that a server was handed
- **THEN** the pages show the matches

#### Scenario: A session has no pair
- **WHEN** a request needs a pair and the handler has none
- **THEN** it is answered with an error

### Requirement: A pair is shown and edited in a browser
The server SHALL offer a page of a pair which shows the two pictures with their
matched lines and the 3D lines, selects a line with its partner, matches, joins
and removes, sets a calibration, reconstructs and saves the results.

#### Scenario: A match is removed and set again
- **WHEN** a person removes the selected match and joins the two lines
- **THEN** the match is there again, set by hand

#### Scenario: A 3D line is selected
- **WHEN** a person selects a matched line that has a 3D line
- **THEN** the 3D line is marked and its depth is shown

#### Scenario: A line has no match
- **WHEN** a line without a partner is selected
- **THEN** no match is offered to be removed

### Requirement: The views of a pair work in a notebook
The views of the matches and of the 3D lines SHALL each be a notebook widget of
a pair. A view that follows another of the same pair SHALL share its selected
lines.

#### Scenario: A line is selected in one view
- **WHEN** a person selects a line in the view of the matches
- **THEN** the view of the 3D lines that follows it has the same selection

#### Scenario: Another pair is followed
- **WHEN** a view is made to follow a view of another pair
- **THEN** it is refused
