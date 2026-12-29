# analyzer-tools Specification

## Purpose
How a Python tool works on the lines of a Line Analyzer session, and how it is
added, run and shown.

## Requirements

### Requirement: A tool is a Python class
A tool SHALL have a name, MAY describe values (a number, a whole number, a
switch, a choice), each with its default and a description, and SHALL receive a
read-only view of the lines, the prepared image, the detector's layers and the
selected line. It SHALL return new lines, as `(n, 6)` or as end points only as
`(n, 4)`, a result to show, a list of these with lines once at most, or nothing.
A session SHALL turn returned lines into one step. A value of the wrong kind or
range, a failing tool, a result that is no array of finite lines and a return of
another kind SHALL be reported as an error naming the tool, with the lines and
the kept results unchanged.

#### Scenario: A tool filters the lines
- **WHEN** a tool that keeps lines longer than a value is run with 30
- **THEN** the current lines are those longer than 30 pixels and the step can
  be undone

#### Scenario: A tool writes into what it was given
- **WHEN** a tool changes the arrays of its view and returns nothing
- **THEN** the session's lines and image are unchanged and no step is added

#### Scenario: A tool fails
- **WHEN** a tool raises or returns an array of another shape
- **THEN** an error names the tool and the lines are unchanged

### Requirement: Tools are listed and added
A session SHALL offer the tools `Flip normals` and `Flip direction` for all
lines, SHALL accept further tools at run time, a later one replacing an added
one of the same name, and SHALL list each tool with its name, its tab and its
values. A built-in tool SHALL NOT be replaced.

#### Scenario: The normals are flipped
- **WHEN** `Flip normals` is run
- **THEN** every line has the opposite normal and its end points swapped

#### Scenario: The direction is flipped
- **WHEN** `Flip direction` is run
- **THEN** every line has its end points swapped and the same normal

#### Scenario: A tool is added again
- **WHEN** a tool is added, changed and added again
- **THEN** the list holds it once, as added last

### Requirement: The web server finds installed tools
The web server and the notebook widget SHALL add to the session they show the
tools that installed packages declare as entry points of the group
`lsfm_analyzer.tools`, keeping a tool the session was given under the same name,
and SHALL start and serve when one of them cannot be loaded, logging which. A
script SHALL be able to add them by a call. No request SHALL carry code to run.

#### Scenario: A broken package
- **WHEN** one declared tool cannot be imported
- **THEN** its name is logged and the others are offered

#### Scenario: A notebook widget
- **WHEN** a widget is made while a package declares a tool
- **THEN** the widget's session offers it

### Requirement: Line positions are optimized
A built-in tool SHALL move lines to the highest mean gradient magnitude within
a given shift and rotation, using the library's precision optimizer, for all
lines or the selected one. The magnitude SHALL be the linear one, not its
square. It SHALL offer the search methods the library was built with: L-BFGS-B,
and BFGS and conjugate gradient where it was built with cppoptlib.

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

### Requirement: A tool shows results of fixed kinds
A tool SHALL show data as a table of named columns of numbers or texts, a plot
of series of points, an 8-bit gray or color picture, or marks of points,
segments and labels on the image. Each SHALL be refused beyond its size limit,
and one run beyond its limit of results and of their
bytes. A run without new lines SHALL make no step.

#### Scenario: A table and lines
- **WHEN** a tool returns fewer lines and a table
- **THEN** the lines are one step and the run gives the table

#### Scenario: Too large
- **WHEN** a tool makes a table of more rows than a table's limit
- **THEN** the run fails, naming the tool, and nothing changes

### Requirement: A session keeps results of the current lines
A session SHALL keep the latest results of each tool that does not follow the
selection, until that tool runs again or is added again, or the lines change or
are dropped. It SHALL report a change of the kept results to its subscribers.

#### Scenario: The lines change
- **WHEN** a line is moved after a tool has shown a table
- **THEN** the session keeps no table

### Requirement: A tool can follow the selection
A tool that says it follows the selection SHALL be listed as following. A run
of it SHALL give its results without keeping them, and SHALL fail if it returns
lines.

#### Scenario: A following tool returns lines
- **WHEN** a following tool returns lines
- **THEN** an error names the tool and the lines are unchanged

### Requirement: Requests carry the results
The answer of `run_tool` SHALL hold the run's results, and a request
`tool_results` SHALL give those the session keeps, the numbers as arrays of the
answer.

#### Scenario: A plot over requests
- **WHEN** a tool with a plot is run by a request
- **THEN** the answer holds the lines and the plot's series as arrays
