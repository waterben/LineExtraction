## MODIFIED Requirements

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

## ADDED Requirements

### Requirement: A tool shows results of fixed kinds
A tool SHALL show data as a table of named columns of numbers or texts, a plot
of series of points, an 8-bit gray or color picture, or marks of points,
segments and labels on the image. Each SHALL be refused beyond its size limit,
and one run beyond 8 results or 32 MiB. A run without new lines SHALL make no
step.

#### Scenario: A table and lines
- **WHEN** a tool returns fewer lines and a table
- **THEN** the lines are one step and the run gives the table

#### Scenario: Too large
- **WHEN** a tool makes a table of more than 50,000 rows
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
