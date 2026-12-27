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
`(n, 4)`, or nothing. A session SHALL turn returned lines into one step. A
value of the wrong kind or range, a failing tool and a result that is no array
of finite lines SHALL be reported as an error naming the tool, with the lines
unchanged.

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
The web server SHALL add to each session the tools that installed packages
declare as entry points of the group `lsfm_analyzer.tools`, and SHALL start
and serve when one of them cannot be loaded, logging which. No request SHALL
carry code to run.

#### Scenario: A broken package
- **WHEN** one declared tool cannot be imported
- **THEN** the server logs its name and offers the others
