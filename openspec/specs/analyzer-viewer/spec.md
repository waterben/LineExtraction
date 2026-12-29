# analyzer-viewer Specification

## Purpose
What a person can do in the Line Analyzer's web front end: load, detect,
tune and inspect.

## Requirements

### Requirement: An image and its lines are shown
The front end SHALL let a person load an image file from their machine and SHALL
show the prepared image with the detected lines drawn over it, with zoom and
pan.

#### Scenario: A loaded image shows its lines
- **WHEN** a person loads an image in a browser and detects
- **THEN** the canvas shows the image and the page states the number of lines,
  which equals the number the core detects with the same settings

### Requirement: A result is tuned in the front end
The front end SHALL offer the detectors, their parameters and presets and the
preprocessing values, and SHALL detect again after a change. It SHALL NOT have
more than one detection in flight, and SHALL send the latest settings when the
running one has answered.

#### Scenario: A changed parameter changes the result
- **WHEN** a person changes a parameter or applies a preset
- **THEN** the page shows the lines of the new settings

#### Scenario: Changes during a detection are collected
- **WHEN** several values change while one detection runs
- **THEN** one further detection is sent, with the last values

#### Scenario: A refused value is reported
- **WHEN** a person enters a value the core refuses
- **THEN** the page shows the core's message and the control shows the value
  still in use

### Requirement: A result is inspected
The front end SHALL show the image layers of the chosen detector, the value of
the shown layer under the pointer, a table of the lines and the profile across
a selected line. A line SHALL be selectable in the image and in the table, and
the table SHALL create rows only for the part in view.

#### Scenario: A line is selected in either place
- **WHEN** a person clicks a line in the image or its row in the table
- **THEN** that line is highlighted in both and its profile is drawn

#### Scenario: A large result keeps the table small
- **WHEN** a detection returns ten thousand lines
- **THEN** the table holds fewer than a hundred row elements and can be
  scrolled to the last line

#### Scenario: A layer is shown
- **WHEN** a person chooses the magnitude layer
- **THEN** the canvas shows it and the pointer reads the layer's value at the
  pixel under it

### Requirement: The full single-image workspace has stable panes

The full browser and notebook viewer SHALL size its image, controls and
results panes from its container and the two splitter positions. The tab
bars and shared controls SHALL keep their bounds when the selected tab,
the full Profile setting, or the content of a pane changes. Overflowing
controls, tables and plots SHALL remain reachable by scrolling within
their pane, with the tab bars outside the scrolling content.

#### Scenario: Tabs and results leave the workspace in place
- **WHEN** a person switches a controls tab, switches Profile or Surface,
  enables full Profile, or a result or error appears
- **THEN** the canvas, panes and shared toolbar bounds stay the same

#### Scenario: The workspace is resized
- **WHEN** a person drags a splitter or adjusts it with the keyboard
- **THEN** only that split changes, using the same limits for both inputs
  and keeping usable space for the canvas and reachable controls
- **AND** the current tab, form values and selected line are retained

#### Scenario: The viewer's container becomes narrower or shorter
- **WHEN** the browser viewport or notebook container changes size
- **THEN** the splits fit the available space within the workspace's
  minimum size and the pane contents reflow or scroll as needed

### Requirement: The shipped script is the compiled source
The repository's JavaScript of the front end SHALL be what the pinned compiler
produces from the TypeScript source, and a check SHALL fail when it is not.

#### Scenario: An edited output fails the check
- **WHEN** the compiled file differs from the compiler's output
- **THEN** the check exits with an error that names the file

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

### Requirement: A change is compared with before
The front end SHALL draw, on request, the lines as they were before the last
step under the current ones, in another color.

#### Scenario: A filter is checked
- **WHEN** a person filters lines and asks to see before
- **THEN** the removed lines are drawn in the other color

### Requirement: Built-in tools and repeating are offered
The front end SHALL show the built-in optimizers and the filter with their
values beside the lines, and after a new detection SHALL offer to repeat the
earlier tool steps.

#### Scenario: Steps are repeated
- **WHEN** a person changes a parameter after running a tool and asks to repeat
- **THEN** the tool runs on the new lines, a step is listed and the offer is gone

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
with the image through zoom, pan, a detection and a change of the image. It
SHALL let a person choose the phase of the last detection, or that phase turned
by the gradient direction, in place of the gradient, where the detector has one.

#### Scenario: Arrows are switched on and off
- **WHEN** a person switches the arrows on, and then off
- **THEN** they are drawn, and then not

#### Scenario: A blur is set
- **WHEN** the arrows are on and the preprocessing changes
- **THEN** they are those of the new prepared image

#### Scenario: The phase of a quadrature detector
- **WHEN** a person chooses the phase with a quadrature detector
- **THEN** the arrows are those of its phase, and follow every new detection

#### Scenario: A detector without a phase
- **WHEN** a person chooses the phase with a detector that has none
- **THEN** the page says so and the gradient arrows stay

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

### Requirement: Every detector of the session can be chosen
The front end SHALL offer every detector of the session, the added ones too, SHALL disable the presets and the profile of a detector that has none, and SHALL report a detector that needs a color image.

#### Scenario: A detector without presets
- **WHEN** a person chooses `LsdHough`
- **THEN** the lines are its lines, and the preset and profile controls are disabled

#### Scenario: A color detector on a gray image
- **WHEN** a person chooses `LsdEL RCMG` for a gray image
- **THEN** the page says that a color image is needed

### Requirement: A detector is tuned with profile sliders
The front end SHALL show sliders for detail, gap tolerance, minimum length and precision and the contrast and noise factors, SHALL set them from the image on request with the image's properties, SHALL apply them on request and detect again, and SHALL reset them.

#### Scenario: A profile is applied
- **WHEN** a person moves the detail slider and applies
- **THEN** the parameter controls show the new values and the lines are detected anew

#### Scenario: Auto from image
- **WHEN** a person asks for the profile of the image
- **THEN** the sliders and factors show the suggested values and no parameter changes until applied

### Requirement: How lines are drawn is chosen
The front end SHALL let a person choose the color of the lines, hide them, and show their normals with a chosen length and marks at their start and end. A hidden line SHALL NOT be picked or dragged in the image. The choices SHALL NOT start a detection.

#### Scenario: Lines are hidden
- **WHEN** a person hides the lines
- **THEN** the canvas shows the image without them and a click on it selects none

#### Scenario: Normals and marks
- **WHEN** a person turns on normals and marks
- **THEN** each line has a normal from its middle, a square at its start and an arrowhead at its end

#### Scenario: Another color
- **WHEN** a person chooses another line color
- **THEN** the lines are drawn in it

### Requirement: A grid can be drawn over the image
The front end SHALL draw on request a grid at round image coordinates over the image and under the lines, or behind the image and over the whole view.

#### Scenario: The grid follows the zoom
- **WHEN** a person turns on the grid and zooms in
- **THEN** the grid's lines stay at round image coordinates, with a finer step where there is room

#### Scenario: The grid behind the image
- **WHEN** a person puts the grid behind the image
- **THEN** it shows around the image and where the image is hidden

### Requirement: What a tool shows is drawn
The front end SHALL draw the tables, plots and pictures of a tool with the
tool's controls and its marks over the image, for runs from the page and for
those a script has made of the session, and SHALL take them away when the
session no longer keeps them.

#### Scenario: A tool shows one result of each kind
- **WHEN** a person runs a tool that returns a table, a plot, a picture and marks
- **THEN** the three are drawn with its controls and the marks over the image

#### Scenario: The lines change
- **WHEN** the lines change after such a run
- **THEN** its results and its marks are gone

#### Scenario: A script runs the tool
- **WHEN** a script runs a tool on the session an open view shows
- **THEN** the view draws what the tool shows

### Requirement: A following tool runs by itself
After a person has run a tool that follows the selection, the front end SHALL
run it again whenever the selection or the lines change, until the person stops
it, and SHALL show what it refuses beside its controls.

#### Scenario: Another line is selected
- **WHEN** a following tool runs and another line is selected
- **THEN** what it shows belongs to that line

#### Scenario: It is stopped
- **WHEN** a person stops it and selects another line
- **THEN** it shows nothing

### Requirement: How the image is drawn is chosen
The front end SHALL let a person hide the image, smooth it, draw it in its colors where it has any, draw it or a layer through a color map, and choose the color of the gradient arrows. These choices SHALL NOT start a detection.

#### Scenario: An image in color
- **WHEN** a person ticks `in color` on an image with colors
- **THEN** the image is drawn in its colors, with the preprocessing applied

#### Scenario: An image without colors
- **WHEN** the image has no colors
- **THEN** `in color` is disabled

#### Scenario: A color map
- **WHEN** a person chooses a color map
- **THEN** the image or the shown layer is drawn through it, and nothing is asked of the session

#### Scenario: The image is hidden
- **WHEN** a person unticks `image`
- **THEN** the lines stay, on the background

#### Scenario: The image is smoothed
- **WHEN** a person ticks `smooth` while zoomed in
- **THEN** neighboring pixels blend

#### Scenario: Another arrow color
- **WHEN** a person chooses another arrow color
- **THEN** the arrows are drawn in it

### Requirement: The view goes to the image or a line
The front end SHALL bring on request the whole image or the selected line into the view.

#### Scenario: To a line and back
- **WHEN** a person selects a line, zooms to it and then fits the image
- **THEN** the line is in the middle of the view, and afterwards the image is fitted again

### Requirement: Detectors are compared in the front end
The front end SHALL run a comparison of the ticked detectors, SHALL show each result as it arrives with its line count, time and scores, SHALL draw the lines of ticked results over the image in colors of their own, and SHALL let a result's detector and preset be chosen.

#### Scenario: Two detectors are compared
- **WHEN** a person ticks two detectors and compares them
- **THEN** two rows appear and ticking one draws its lines

#### Scenario: Another image is loaded
- **WHEN** the image changes after a comparison
- **THEN** its lines are no longer drawn and the view says it is of an image shown before

### Requirement: Parameters are searched from the front end
The front end SHALL offer the chosen detector's parameters with their default ranges, SHALL run a search over the ticked ones against the chosen ground truth, SHALL show its progress and the best score so far, SHALL let it be cancelled, and SHALL set a found configuration on request.

#### Scenario: A search result is applied
- **WHEN** a person applies the best configuration of a search
- **THEN** the detector has its values and the image is detected anew

### Requirement: The line graph can be drawn
The front end SHALL draw on request the nodes of the line graph and their links over the image, marking nodes on one edge apart from junctions between edges, and SHALL draw it anew after the lines change.

#### Scenario: The graph is switched on and off
- **WHEN** a person switches the line graph on, and then off
- **THEN** it is drawn with the counts of its nodes, and then not

### Requirement: The quality surface is computed and drawn as chosen
The front end SHALL let a person choose the surface's source, how it samples along a line, how it is drawn and what is drawn around it, and look at it from either side. Choices of drawing and of view SHALL NOT ask the session for anything.

#### Scenario: Another source and sampling
- **WHEN** a person chooses the detector's layer and a number of samples
- **THEN** the surface is that of the layer with that many samples along the line

#### Scenario: Another style
- **WHEN** a person chooses another style, frame or side
- **THEN** the surface is drawn so, and nothing is asked

### Requirement: The profile plot is drawn as chosen
The front end SHALL let a person hide the deviation of the profile across a line and hold its axis until it is fitted again.

#### Scenario: The deviation is hidden
- **WHEN** a person unticks `deviation`
- **THEN** the mean is drawn without it

#### Scenario: The axis is held
- **WHEN** a person unticks `auto fit`
- **THEN** the axis stays until **Fit** or `auto fit`

### Requirement: Examples are loaded
The front end SHALL offer the example images by name and load a chosen one, with its ground truth where it has one. It SHALL NOT send a path.

#### Scenario: An example with ground truth
- **WHEN** a person chooses such an example
- **THEN** its image is detected and its ground truth is there to evaluate against

### Requirement: Scaling is chosen and parameters are reset
The front end SHALL let a person choose how a scaled image is resampled and set the detector's parameters back to those of a new detector.

#### Scenario: Another scaling
- **WHEN** a person chooses another interpolation of a scaled image
- **THEN** the image is prepared with it and detected again

#### Scenario: Parameters are reset
- **WHEN** a person resets the parameters after changing one
- **THEN** each control states the detector's own value

### Requirement: The table states a line's geometry
The front end SHALL let a person have the line table state each line's distance from the origin, normal and center in place of its ends.

#### Scenario: Geometry
- **WHEN** a person chooses the geometry columns
- **THEN** each row states distance, normal, center and length

### Requirement: The page explains its parts
The front end SHALL offer a guide for each of its parts and built-in line tools,
opened by a button beside the part and listed in a help section. A guide SHALL
describe what the front end does, state for each built-in tool every value with its
default, and stay open while the part is used.

#### Scenario: Help is opened
- **WHEN** a person opens the help
- **THEN** every guide is listed with what it is about

#### Scenario: A guide beside its part
- **WHEN** a person presses the guide button of a part
- **THEN** its guide opens beside the part and leaves the controls usable
- **AND** Escape, the guide's close button or the same button closes it

#### Scenario: The views of two pictures
- **WHEN** a person presses the guide button of the matches view or of the 3D lines view
- **THEN** the guide of matching or of the 3D lines opens
