# analyzer-core Specification

## Purpose
The state of one Line Analyzer session without any user interface, and the
requests a front end sends to it.

## Requirements

### Requirement: A session needs no web framework
The package SHALL import and run with `numpy`, `Pillow` and the `lsfm` bindings alone, and SHALL NOT import a contrib module.

#### Scenario: A script analyzes an image
- **WHEN** a script creates a session, loads an image and detects
- **THEN** it receives the lines, and no web framework and no contrib module has been imported

### Requirement: An image is loaded and prepared
A session SHALL accept an image as an 8-bit array or as the bytes of an image file, SHALL turn a color image into gray values, keeping its colors for the detectors that read color, and SHALL apply scale, noise and Gaussian blur as set, always starting from the loaded image. It SHALL turn and mirror an image file as its EXIF orientation says, and SHALL take a file whose orientation cannot be read as it is stored.

#### Scenario: A color file is loaded
- **WHEN** the bytes of a color PNG are loaded
- **THEN** the session's image is its 8-bit gray version of the same size

#### Scenario: A phone photo is loaded
- **WHEN** a JPEG is loaded whose EXIF orientation says to turn it by a quarter
- **THEN** the session's image is the turned one, with width and height swapped

#### Scenario: Preprocessing is changed twice
- **WHEN** blur is set and then set back to zero
- **THEN** the prepared image equals the loaded gray image

#### Scenario: The input is no image
- **WHEN** bytes that no decoder reads, or an array of another shape or type, are loaded
- **THEN** the session reports an error and keeps the image it had

### Requirement: Every line of a detection arrives in one array
A session SHALL offer the detectors `LsdBurns`, `LsdCC`, `LsdCP`, `LsdEL`, `LsdEP`, `LsdFBW`, `LsdHoughP`, `LsdED`, `LsdES`, `LsdHough` and the `LsdEL` variants `QFSt Odd`, `SQ Odd`, `SQF Odd`, `SQLGF Odd`, `QFSt Even`, `SQ Even`, `SQF Even`, `SQLGF Even`, `PCLG`, `PCSQ`, `PCLSq`, `PCLSqf`, `RMG` and `RCMG`, and a detection SHALL return all lines as one `(n, 6)` array that no later call changes.

#### Scenario: A second detection follows
- **WHEN** an array of lines is kept and another detection runs on another image
- **THEN** the kept array is unchanged

#### Scenario: Every built-in detector runs
- **WHEN** each built-in detector detects on a color image of a drawn square
- **THEN** each returns an array of shape `(n, 6)` with lines on the square's sides

### Requirement: Parameters are described and set
A session SHALL list each parameter of the chosen detector with its name, type, value and description, and SHALL reject an unknown name or a value of another type without changing any parameter. A value on which the detector would crash or not return SHALL be rejected the same way.

#### Scenario: A parameter is set
- **WHEN** a listed parameter is set to a value of its type
- **THEN** the next list shows that value and the next detection uses it

#### Scenario: A value that would crash the detector is set
- **WHEN** a negative split distance is set
- **THEN** an error names the parameter and all values are as before

#### Scenario: A wrong value is set
- **WHEN** an unknown name or a text for a number is set
- **THEN** an error names the parameter and all values are as before

#### Scenario: A detector would not return
- **WHEN** a phase congruency detector is given 100000 scales
- **THEN** an error names the parameter and all values are as before

### Requirement: Presets are applied
A session SHALL apply the `fast`, `balanced` and `accurate` presets of the chosen detector from the repository's preset file.

#### Scenario: A preset is applied
- **WHEN** the `balanced` preset of a detector is applied
- **THEN** each parameter the preset names has the preset's value

### Requirement: Image layers are computed when asked for
A session SHALL list the layers of the chosen detector and SHALL compute a layer only when it is asked for: as 8 bit for display with the range it was mapped from, or as the exact value at one pixel.

#### Scenario: A layer is shown
- **WHEN** a layer is asked for after a detection
- **THEN** the answer is an 8-bit array of the layer's size whose 0 and 255 stand for the returned lowest and highest value

#### Scenario: A value is read
- **WHEN** the value at a pixel is asked for
- **THEN** it equals the layer's value there, and a pixel outside the image is an error

#### Scenario: A quadrature detector
- **WHEN** the layers of an `LsdEL` with a quadrature filter are listed
- **THEN** they include the filter's even and odd response, energy and phase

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

### Requirement: Requests are answered with a header and buffers
The request interface SHALL take a JSON-compatible header and a list of binary buffers, SHALL answer with the same two, and SHALL answer a faulty request with an error message while the session stays usable.

#### Scenario: A detection over the interface
- **WHEN** an image is sent as a buffer and a detection is requested
- **THEN** the answer's header gives the line count and its buffer holds the lines' numbers

#### Scenario: A faulty request
- **WHEN** a request names no known operation or lacks a needed field
- **THEN** the answer says what is wrong and the next request is answered as usual

### Requirement: One request at a time, and the newest detection wins
A session SHALL handle one request at a time, and SHALL answer a detection request that waited while a newer detection request arrived as superseded, without running it.

#### Scenario: Three detections arrive while one runs
- **WHEN** further detection requests arrive during a detection
- **THEN** only the newest of the waiting ones runs, and the others are answered as superseded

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

### Requirement: The lines before a step are kept
A session SHALL answer the lines as they were before the last step, and none
where there is no step.

#### Scenario: After a filter
- **WHEN** a filter removed lines
- **THEN** the lines before the last step are the unfiltered ones

### Requirement: Tool steps are repeated
After a new detection, a session SHALL offer to run again, in order, the tool
steps of the dropped history that named no line, and SHALL run them as steps.
A tool that fails SHALL stop the repetition with its message and keep the steps
already made. The steps SHALL be offered once: not again before the next
detection, unless every step the repetition made is undone. A history whose tool
steps were all made by a repetition SHALL leave the earlier steps to repeat.

#### Scenario: A detection with other settings
- **WHEN** lines were joined and filtered, the detection runs again and the
  steps are repeated
- **THEN** the new lines are joined and filtered, as two steps

#### Scenario: Asked twice
- **WHEN** the steps were repeated
- **THEN** none is offered until they are undone or the detection runs again

#### Scenario: A repetition that was stopped
- **WHEN** a tool stops the repetition and the detection runs again
- **THEN** all the earlier steps are offered again

#### Scenario: A moved line
- **WHEN** a line was moved and the detection runs again
- **THEN** the move is not among the steps to repeat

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

### Requirement: Phase arrows are computed from a detection
A session SHALL return, for square blocks, one arrow each at the mean phase of
the last detection's quadrature filter, weighted by its energy, or at the sum of
gradient direction and phase, for the blocks whose mean energy is above a
threshold. It SHALL refuse a detector without a phase and a session without a
detection.

#### Scenario: A step edge
- **WHEN** the phase arrows of a vertical step edge are asked for, with a block
  that has the edge in its middle
- **THEN** its arrow is horizontal

#### Scenario: No phase
- **WHEN** they are asked for with a detector without a quadrature filter
- **THEN** the session says it has no layer `phase`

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

### Requirement: Detectors are added to a session
A session SHALL take a further detector by a name and a factory, and SHALL offer it like a built-in one, with its parameters and, where the preset file and the profiles know its name, its presets and profile. It SHALL refuse the name of a built-in detector and a factory that gives no detector.

#### Scenario: An added detector is used
- **WHEN** a detector is added under a new name, chosen and run
- **THEN** the lines are that detector's and the name is among the session's detectors

#### Scenario: A built-in name is refused
- **WHEN** a detector is added as `LsdCC`
- **THEN** the session reports an error and its detectors are as before

### Requirement: A color detector reads the color image
`LsdEL RCMG` SHALL detect on the loaded image's colors with the preprocessing applied, and SHALL report an error for an image without colors. Every other detector SHALL read the gray image.

#### Scenario: An edge between two colors of one gray value
- **WHEN** an image of two colors that convert to one gray value is detected by `LsdEL RCMG` and by `LsdEL`
- **THEN** `LsdEL RCMG` finds the edge and `LsdEL` finds none

#### Scenario: A gray image
- **WHEN** `LsdEL RCMG` detects on a gray image
- **THEN** an error says that it needs a color image

### Requirement: A profile sets the parameters of a detector
A session SHALL derive profile values from the prepared image, and SHALL set the parameters of the chosen detector from four values of 0 to 100 and two factors, as the profiles of `libs/algorithm` give them. For an `LsdEL` variant the values SHALL be carried over to its balanced preset and the kernel size SHALL stay. A detector without a profile SHALL be refused.

#### Scenario: A profile is applied
- **WHEN** a profile with a higher detail than the default is applied to `LsdCC`
- **THEN** its thresholds have the values the library's profile gives

#### Scenario: A variant keeps its preset in the middle
- **WHEN** the default profile is applied to `LsdEL QFSt Odd`
- **THEN** the parameters its balanced preset names have the preset's values, and its kernel size is as before

#### Scenario: A detector without a profile
- **WHEN** a profile is applied to `LsdHough`
- **THEN** an error says so and no parameter changes

#### Scenario: The image suggests a profile
- **WHEN** a profile is asked for after an image is loaded
- **THEN** the answer holds the image's four properties and the values the library's analyzer suggests

### Requirement: Edge segments are a layer
A session SHALL list the layer `edge_segments` for a detector that links edge pixels into segments before it fits lines, with the segment's index at each pixel and -1 outside every segment.

#### Scenario: The segments of a linking detector
- **WHEN** the layer is asked for after a detection of such a detector
- **THEN** it equals the detector's segment map

#### Scenario: A detector that links nothing
- **WHEN** the detector has no segment map
- **THEN** the layer is not listed

### Requirement: Connected lines are given as a graph
A session SHALL answer which of its current lines are connected, with the settings `le_lsd.LineGraphBuilder` has by default: the position and type of each node, and per line at a node the node and the point of the line that belongs to it.

#### Scenario: The graph of a detection
- **WHEN** the graph is asked for after a detection
- **THEN** it has the builder's nodes and each link ends on its line

#### Scenario: Lines that were edited
- **WHEN** a step has changed the lines
- **THEN** the graph is of the changed lines

### Requirement: Long work runs beside the requests
The request interface SHALL run a comparison and a parameter search outside the request that starts them, on forks of the session, SHALL answer their progress and results on request, and SHALL end one on request. A request handler SHALL run at most one of them, ending the one before, and closing the handler SHALL end it. A faulty request to start one SHALL be refused at once and SHALL leave the one that runs.

#### Scenario: A detection while a comparison runs
- **WHEN** a detection is requested while a comparison runs
- **THEN** it is answered before the comparison ends, and the comparison is not changed by it

#### Scenario: A search is cancelled
- **WHEN** a search is cancelled
- **THEN** its state becomes `cancelled` and it answers what it has tried

#### Scenario: The front end is gone
- **WHEN** a connection ends while its job runs
- **THEN** the job ends after the detection that runs

#### Scenario: The image changes during a job
- **WHEN** another image is loaded while a comparison runs
- **THEN** its progress says that it is not of the current image
