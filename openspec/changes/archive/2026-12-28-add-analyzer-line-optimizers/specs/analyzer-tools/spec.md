# Spec Delta

## ADDED Requirements

### Requirement: Line positions are optimized
A built-in tool SHALL move lines to the highest mean gradient magnitude within
a given shift and rotation, using the library's precision optimizer, for all
lines or the selected one. The magnitude SHALL be the linear one, not its
square.

#### Scenario: A line beside an edge
- **WHEN** a line one pixel beside a step edge is optimized with a shift of 2
- **THEN** it lies on the edge

#### Scenario: Only the selected line
- **WHEN** the tool is run for the selected line
- **THEN** every other line is unchanged

### Requirement: Broken lines are joined
A built-in tool SHALL join nearly collinear lines with the library's continuity
optimizer, optionally bridging larger gaps where the gradient supports it. A
joined line SHALL keep the side the normal of its first line points to. The
result SHALL be the one a comparison of every pair of lines gives.

#### Scenario: Two pieces of one edge
- **WHEN** two collinear lines with a gap of 3 pixels are joined
- **THEN** one line spans both and its normal points where theirs did

#### Scenario: Many lines
- **WHEN** ten thousand lines are joined
- **THEN** the result equals the pairwise comparison's

### Requirement: Lines are filtered by significance
A built-in tool SHALL compute for each line the negative decimal logarithm of
its number of false alarms, by the minimum gradient magnitude along it or by
the agreement of the gradient orientation with its normal, and SHALL keep the
lines at or above a threshold, or a given number of the best ones. By
orientation a line SHALL be scored for both sides of its normal and the larger
value SHALL count, as the side the normals point to differs between detectors.

#### Scenario: Noise lines go
- **WHEN** a result with a line on an edge and a line in noise is filtered with
  threshold 0
- **THEN** the line on the edge stays and the line in noise goes

#### Scenario: The best ones are kept
- **WHEN** the two best of five lines are asked for
- **THEN** the two with the highest value remain, in their order
