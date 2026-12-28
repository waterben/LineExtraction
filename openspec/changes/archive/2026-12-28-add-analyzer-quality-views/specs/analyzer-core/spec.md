# Spec Delta

## ADDED Requirements

### Requirement: The quality of a line is sampled over shift and rotation
A session SHALL return, for a line of the current result or the place a move
would put it, the mean linear Sobel magnitude of the prepared image on a grid of
shifts along the line's normal and rotations about its center, with the value at
the line and the position and value the library's precision optimizer finds
within the same ranges. Shift and rotation SHALL have the meaning they have for
a move. It SHALL change no line.

#### Scenario: A line beside an edge
- **WHEN** the surface of a line one pixel beside a step edge is asked for with
  a shift of 2
- **THEN** the best position lies on the edge and its value is above the value
  at the line

#### Scenario: The middle of the grid
- **WHEN** a surface is asked for with an odd number of samples
- **THEN** its middle value is the value at the line

#### Scenario: A grid that cannot be
- **WHEN** an even number of samples, or one outside 3 to 101, is asked for
- **THEN** an error says so

### Requirement: Gradient arrows are computed from the image
A session SHALL return, for square blocks of the prepared image, one arrow each
along the block's mean Sobel gradient, centered on the block and at most as long
as the block is wide, for the blocks whose mean magnitude is above a threshold.
The length SHALL follow the gradient's length, or be the block's width where
scaling is off. It SHALL need no detection.

#### Scenario: A step edge
- **WHEN** the arrows of an image with a vertical step edge are asked for
- **THEN** every arrow is horizontal, lies at the edge and points to the
  brighter side

#### Scenario: A flat image
- **WHEN** the arrows of an image of one gray value are asked for
- **THEN** there is none

### Requirement: A line is sampled at points
A session SHALL return the values of the prepared image or of a layer at the
points given by positions along a line, measured from its first end point, and
offsets along its normal, interpolated as chosen, and NaN where a point is
outside what can be interpolated. The mean and deviation profile SHALL take a
sample distance along the line and an interpolation, by default one pixel and
bilinear.

#### Scenario: Along an edge
- **WHEN** the values along a line on the bright side of a step edge are asked
  for
- **THEN** each is the bright gray value

#### Scenario: A cross-section
- **WHEN** the values at one position and at offsets across the edge are asked
  for
- **THEN** they are the two gray values, on their sides

#### Scenario: Beyond the border
- **WHEN** a point lies outside the image
- **THEN** its value is NaN

### Requirement: Surfaces, arrows and samples travel as arrays
The request interface SHALL answer surfaces, arrows and samples as binary
buffers, and the computations of the surface, the gradient and the optimizer
SHALL let other Python threads run while they work.

#### Scenario: A surface over the interface
- **WHEN** a surface is requested
- **THEN** the grid is a buffer and the header describes it

#### Scenario: A long computation
- **WHEN** a surface of a long line is computed in one thread
- **THEN** another thread runs meanwhile
