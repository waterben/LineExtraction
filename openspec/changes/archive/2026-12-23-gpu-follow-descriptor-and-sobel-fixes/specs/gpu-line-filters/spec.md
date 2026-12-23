## MODIFIED Requirements

### Requirement: The CPU path gives the pairs of the CPU filters

On the CPU `candidates` SHALL return the pairs that `StereoLineFilter::create` and
`MotionLineFilter::create`, called with match counts, give for the same lines and
settings, each once, sorted by the index of the first line and then by that of the
second. The motion filter SHALL take the movement of the image between the two frames,
and the largest distance of two lines in pixels, 200 by default and 0 for no limit,
which is measured after that movement. A spec outside the range the CPU filter accepts,
or not finite, or without an image size, or with a negative angle or distance, MUST be
refused with `std::invalid_argument`, and so MUST a line that is not finite or reaches
beyond 2^24 pixels from the origin, a line of the new frame that reaches beyond 4096
bins of the motion filter, and a line of the previous frame that leaves its grid of bins
after the movement.

#### Scenario: Equal to the CPU filters

- **WHEN** two sets of lines in many directions are filtered on the CPU with
  several settings
- **THEN** the pairs are those of `create`

#### Scenario: Directions on both sides of zero degrees

- **WHEN** a line of 1 degree and one of 359 degrees are compared with a largest
  difference of 3 degrees
- **THEN** the motion filter keeps the pair

#### Scenario: One near end keeps a motion pair

- **WHEN** the start points of two lines are farther apart than the largest distance and
  their end points are not
- **THEN** the motion filter keeps the pair, and leaves it out where both are farther
  apart

#### Scenario: Bad input is refused

- **WHEN** the image height is zero, the overlap is above one, a line is not
  finite, or a moved line lies far outside the image
- **THEN** `std::invalid_argument` is thrown
