# Spec Delta

## ADDED Requirements

### Requirement: The quality surface of a selected line is shown
The front end SHALL draw, on request, the quality surface of the selected line
as a 3D surface on a 2D canvas, filled and meshed, with marks at the current and
the best position and their shift, rotation and value as text. Dragging with the
mouse SHALL rotate it, and a button SHALL restore the first view. It SHALL
follow the selected line and a move that is not kept, and SHALL ask for no
surface while it is not shown.

#### Scenario: A line is chosen
- **WHEN** the surface view is open and a line is selected
- **THEN** its surface is drawn with both marks

#### Scenario: The surface is turned
- **WHEN** a person drags across the surface
- **THEN** it is drawn from another side

#### Scenario: The view is closed
- **WHEN** another view is shown and a line is selected
- **THEN** no surface is requested

### Requirement: Gradient arrows are drawn over the image
The front end SHALL draw the gradient arrows over the image on request, with
values for the block size, the threshold and the scaling, and SHALL keep them
with the image through zoom, pan, a detection and a change of the image.

#### Scenario: Arrows are switched on and off
- **WHEN** a person switches the arrows on, and then off
- **THEN** they are drawn, and then not

#### Scenario: A blur is set
- **WHEN** the arrows are on and the preprocessing changes
- **THEN** they are those of the new prepared image

### Requirement: The full profile of a selected line is shown
The front end SHALL draw the mean and deviation across the selected line, the
cross-section at a chosen position, and the values along the line, of the shown
image or layer, with values for the range, the offsets per pixel, the sample
distance and the interpolation. It SHALL state the value at the chosen position
on the line, and SHALL mark that position in the image. A line of any length
SHALL be sampled along at no more than 10,000 positions, spaced evenly.

#### Scenario: A very long line
- **WHEN** a line has more than 10,000 sample distances
- **THEN** its values along are shown at 10,000 positions and the page stays
  connected

#### Scenario: A position is chosen
- **WHEN** a person moves the position along the line
- **THEN** the cross-section, the stated value and the mark in the image follow

#### Scenario: A wider range
- **WHEN** a person sets a range of 8 pixels and 4 offsets per pixel
- **THEN** the profile across the line runs from -8 to 8 in steps of 0.25
