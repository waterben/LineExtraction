# analyzer-evaluation Specification

## Purpose
Measures detected line segments against ground truth, in the library, the
analyzer's session and its front end.

## Requirements

### Requirement: Lines are matched with ground truth as the inspector matches them
The library SHALL give, for a truth line and a detected line, the error value,
length difference and end distances that the application's Ground Truth
Inspector computes, and the angle between the two lines' orientations, at most
90 degrees whatever their directions. It SHALL match every detected line that
passes all set checks of distance, angle and error to every truth line.

#### Scenario: A line beside a truth line
- **WHEN** a line runs parallel to a truth line at 1 pixel, in its direction
- **THEN** its error is 1 and it matches under the default checks

#### Scenario: A line that crosses a truth line
- **WHEN** a line's ends lie on different sides of the truth line
- **THEN** its error is the inspector's weighted value of the two parts

#### Scenario: A check is left out
- **WHEN** the distance check is unset and a line lies 3 pixels away with the angle within bounds and no error check
- **THEN** the line matches

#### Scenario: Opposite directions
- **WHEN** a truth line has angle 0 and a line on it has angle 180 degrees
- **THEN** the angle difference is 0 and the line matches under the angle check

### Requirement: Detected lines are scored against ground truth
The library SHALL name the one-to-one pairs of `AccuracyMeasure`, by the mean
distance of the end points, and the session SHALL give precision, recall, F1,
sAP at 5, 10 and 15 pixels, the three counts and each line's partner.

#### Scenario: One line matches, one does not
- **WHEN** two lines are evaluated against two truth lines of which one is near one line
- **THEN** precision and recall are 0.5 and the partners name that pair only

#### Scenario: Nothing to evaluate
- **WHEN** there is no ground truth, no image chosen among several, or no detection
- **THEN** the session refuses and says which is missing

### Requirement: Ground truth files are read strictly and within bounds
The library SHALL read ground truth in the CSV format `image_name,x1,y1,x2,y2`
and the text format `x1,y1,x2,y2`, and SHALL refuse a file whole, naming the
line, when any line is malformed, holds a number that is not finite or out of
range, has no length, or when a bound on size, lines or names is passed.
Normalized coordinates SHALL be converted as the inspector converts them.

#### Scenario: The generator's files
- **WHEN** a file as `tools/scripts/generate_example_gt.py` writes it, with CRLF line ends, is read
- **THEN** every segment is read with its image name

#### Scenario: A malformed line
- **WHEN** a file holds a missing field, a trailing character, `nan`, a quote or a zero-length segment
- **THEN** reading fails with the line number and nothing is loaded

#### Scenario: A file too large
- **WHEN** a file passes the bound on bytes, segments or segments per image
- **THEN** reading fails with the bound

#### Scenario: Normalized coordinates
- **WHEN** a normalized file is read with the default options for an image of given rows
- **THEN** the points are scaled, shifted by the offset and flipped vertically

### Requirement: A session holds ground truth for its image
A session SHALL load, choose, show and clear ground truth without a web
framework, SHALL keep it when the image changes, and SHALL keep what it had
when a file is refused. A path in a request SHALL NOT be opened.

#### Scenario: A file with several images
- **WHEN** a file of two images is loaded
- **THEN** none is chosen until a name is chosen

#### Scenario: A refused file
- **WHEN** a second file is refused
- **THEN** the first ground truth is still there

#### Scenario: Another view of a widget
- **WHEN** one view of a notebook loads or clears ground truth
- **THEN** the other views show the change

### Requirement: Evaluation travels as arrays and keeps pace with the application
Lines, truth lines, partners and matches SHALL cross between the front end, the
session and the library as arrays, the library calls SHALL release Python's
lock, and a request to evaluate or match 10,000 lines against 1,000 truth lines
SHALL take at most a fifth longer than the library calls alone. The session
SHALL refuse more than 20,000,000 pairs or 1,000,000 matches.

#### Scenario: Too much to compare
- **WHEN** lines times truth lines pass 20,000,000
- **THEN** the request is refused before matching

#### Scenario: Matches come as two arrays
- **WHEN** the matches are asked for
- **THEN** the answer holds one array of index pairs and one of values

### Requirement: The front end shows ground truth and the scores
The front end SHALL load a ground truth file, with the options for normalized
coordinates, offer the images it names, draw the chosen truth lines over the
image, show the scores with the match threshold, and color matched and unmatched
lines and truth lines apart, with a legend that says which matching is shown.

#### Scenario: Evaluate a detection
- **WHEN** ground truth is loaded and the lines are evaluated
- **THEN** the scores are shown and matched and unmatched lines differ in color

#### Scenario: The lines change
- **WHEN** the lines change after an evaluation
- **THEN** the old scores are cleared

#### Scenario: A name from a file
- **WHEN** an image name holds markup
- **THEN** it is shown as text

### Requirement: A ground truth line is inspected
The front end SHALL list the truth lines and, for the chosen one, chosen in the
list or in the image, the lines that match it with their values, and SHALL
highlight them, alone on request. It SHALL show the values of any chosen truth
line and chosen detected line. It SHALL offer no way to edit ground truth.

#### Scenario: Choose a truth line
- **WHEN** a truth line is clicked after matching
- **THEN** its matches are listed with error, angle, length and end distances and highlighted

#### Scenario: A missed truth line
- **WHEN** the chosen truth line has no match
- **THEN** the list is empty, and choosing a detected line shows the pair's values

### Requirement: Two runs are compared
On request the front end SHALL keep the matches from before a change of the
lines beside the matches after it, SHALL give the change of the error in percent
where both have as many matches, and SHALL save both as LaTeX tables in the
inspector's layout.

#### Scenario: Optimize and compare
- **WHEN** comparing is on and a tool changes the lines
- **THEN** the old and the new matches are listed with the change in percent

#### Scenario: Different counts
- **WHEN** the two sets differ in size
- **THEN** no percentage is given

#### Scenario: Save
- **WHEN** the comparison is saved
- **THEN** a text file holds a table of the old matches, one of the new and, where given, one of the percentages
