# Spec Delta

## ADDED Requirements

### Requirement: A line is changed
A session SHALL move a line of the current result by a shift along its normal,
a rotation in degrees about its center and a move of each end along the line,
positive from its first point towards its second, applied in this order, and SHALL set a line's two end points. A moved line
SHALL keep the side its normal points to. A change SHALL be refused, with the
lines unchanged, for a line that does not exist, a value that is not a finite
number, or a result without length. A session SHALL also answer where a move
would put a line without changing anything.

#### Scenario: A line is shifted
- **WHEN** a line with the normal (1, 0) is shifted by 2 pixels
- **THEN** both end points move 2 pixels in x and the other lines are unchanged

#### Scenario: A move is only asked about
- **WHEN** the result of a move is asked for without keeping it
- **THEN** the answer is the moved line and the session's lines are unchanged

#### Scenario: A line is set by its end points
- **WHEN** both end points of a line are set
- **THEN** the line runs from the first to the second and its normal is
  perpendicular to it, on the side it was

#### Scenario: A change without length is refused
- **WHEN** both ends are moved so far that nothing is left of the line
- **THEN** an error says so and the lines are unchanged

### Requirement: Changes are steps that can be undone
Every change of the lines after a detection SHALL be a step with a text that
names it. A session SHALL list the steps and SHALL undo the last one, for at
least the last 50. A detection and everything that drops the lines SHALL drop
the steps. An array of lines handed out earlier SHALL NOT change.

#### Scenario: Two changes are undone
- **WHEN** two lines are changed and undo is called twice
- **THEN** the lines equal the detected ones and no step is listed

#### Scenario: Nothing is left to undo
- **WHEN** undo is called with no step
- **THEN** an error says so and the lines are unchanged

#### Scenario: A detection starts over
- **WHEN** a line is changed and the detection runs again
- **THEN** the lines are the detected ones and no step is listed

### Requirement: The session writes its script
A session SHALL write a Python script that sets the detector, the
preprocessing and the parameters that differ from their defaults, detects and
repeats every step. It SHALL name the image file as something the reader
fills in, and SHALL say where the script cannot repeat the session exactly: for
added noise and for tools the script does not add.

#### Scenario: The script repeats the lines
- **WHEN** the script of a session with a preset, a changed line and a flip is
  run on the same image
- **THEN** its session ends with the same lines

## MODIFIED Requirements

### Requirement: The profile of a line is sampled
A session SHALL return mean and standard deviation of the prepared image or of a
layer along a line of the current result for a list of sideways offsets along
the line's normal, and SHALL do the same for the place a move would put the
line, without moving it.

#### Scenario: A profile across a step edge
- **WHEN** the profile across the line of a step edge is asked for
- **THEN** the means on the two sides are the two gray values

#### Scenario: A profile of a move that is not kept
- **WHEN** the profile is asked for with a shift of 1 pixel
- **THEN** it equals the profile of the line shifted by 1 pixel, and the lines
  are unchanged
