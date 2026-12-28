# analyzer-stereo Specification

## Purpose
Matches the lines of two pictures of one scene and, with calibrated cameras,
computes their 3D lines.

## Requirements

### Requirement: A pair holds a session for each picture
A pair SHALL hold one full analyzer session for the left and one for the right
picture, so that each is loaded, detected, tuned and edited as a single picture
is. The pair and both sessions SHALL share one lock.

#### Scenario: Two pictures are detected
- **WHEN** both sides of a pair have a picture and the pair detects
- **THEN** each session holds its lines

#### Scenario: A side has no picture
- **WHEN** a pair detects with a picture missing
- **THEN** it fails with an error that names the side

### Requirement: Lines are matched by a chosen matcher
A pair SHALL match the lines of its sides with the matchers `lbd`, `pairwise`,
`graph` and `stereo`, each with values that it declares with their ranges. No
line SHALL be in two matches. A matcher or value it does not know, sets too
large to match and lines that changed while it matched SHALL be refused. The
`stereo` matcher SHALL refuse cameras that are not rectified.

#### Scenario: A picture and its shifted copy
- **WHEN** a pair of a picture and its copy moved sideways is matched with any matcher
- **THEN** most matches join a line with its moved copy

#### Scenario: A line changes while matching
- **WHEN** a line of a side changes between the start and the end of a matching
- **THEN** the matching fails and no matches are kept

### Requirement: Matches can be set by hand
A pair SHALL take a whole set of matches, add one and remove one, and refuse
rows that no line has and a line in two matches.

#### Scenario: A line is matched anew
- **WHEN** a match is added for a line that is in another match
- **THEN** the other match is gone and the new one is there

### Requirement: 3D lines are made of matches and a calibration
With two cameras a pair SHALL give each match a 3D line where the planes through
each camera and its image line cut, for rectified and for turned cameras, with
the preprocessing scale of a session taken into account. A match whose line lies
within a least angle of its epipolar line, or behind a camera, SHALL get no line
and a reason. A picture of another size than the calibration states SHALL be
refused.

#### Scenario: A rectified pair of known depth
- **WHEN** the matches of a pair with one disparity are reconstructed
- **THEN** every line lies at the depth of that disparity

#### Scenario: A level line of a rectified pair
- **WHEN** a match runs along a row
- **THEN** it has no 3D line and its reason is `epipolar`

#### Scenario: A Middlebury scene
- **WHEN** a calibration is read from the content of a `calib.txt`
- **THEN** it describes a rectified pair with the picture size of the file

### Requirement: Results follow the lines
Matches SHALL stay while the lines keep their rows and be dropped otherwise, and
3D lines SHALL be dropped with any change of a line, of the matches or of the
calibration. A listener SHALL be told what changed.

#### Scenario: A line is moved
- **WHEN** a line of a side is moved after matching and reconstruction
- **THEN** the matches stay and the 3D lines are gone

#### Scenario: Another picture
- **WHEN** a side loads another picture
- **THEN** matches and 3D lines are gone

### Requirement: Matches and 3D lines are written out
A pair SHALL write its matches as CSV with both lines of each, and its 3D lines
as CSV and as a Wavefront OBJ file of line elements.

#### Scenario: Export
- **WHEN** a reconstructed pair is exported
- **THEN** each file holds one entry per match or 3D line
