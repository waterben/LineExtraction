# analyzer-live-view Specification

## Purpose
Lets the front ends follow and change a session that a script holds, and has the
session write the files the front ends save.

## Requirements

### Requirement: A session reports its changes
A session SHALL count a revision that rises with every call that changes its
image, settings, lines, ground truth, tools or the results they show, and SHALL tell every subscriber
of each such call once, with the parts that changed and whether a view may keep
its selection. A call that changes nothing SHALL report nothing. A subscriber
that raises SHALL NOT make the call fail.

#### Scenario: A change from a script
- **WHEN** a subscriber is registered and a script moves a line
- **THEN** the subscriber is told once, the revision has risen and the
  selection may be kept

#### Scenario: Nothing changes
- **WHEN** a script sets a parameter to the value it has
- **THEN** nothing is reported

#### Scenario: A detection that fails
- **WHEN** a detection fails inside the detector and drops the lines
- **THEN** the loss of the lines is reported

### Requirement: A session is used from several threads
Every public call of a session SHALL run alone, and a caller SHALL be able to
hold the session over several calls. One request of a front end SHALL see and
change the session without a change from another thread in between.

#### Scenario: A script and a page at once
- **WHEN** one thread detects while another reads lines and layers
- **THEN** each call returns a complete result of one state

### Requirement: The web app follows a script's session when asked to
A web server SHALL give every connection a session of its own unless it was
handed one. A handed session SHALL be the session of every connection, and every
connection SHALL be told of a change it did not make itself. The installed tools
and detectors SHALL be added to a handed session only under names it does not
have.

#### Scenario: Off by default
- **WHEN** two pages are opened on a server that was handed no session
- **THEN** what one page does is not seen on the other

#### Scenario: A script's change shows on the page
- **WHEN** the server holds a script's session and the script moves a line or
  loads another image
- **THEN** the open page shows it without being reloaded

#### Scenario: A page's change is in the script
- **WHEN** a line is moved on that page
- **THEN** the script's session holds the moved line, and another open page
  shows it

### Requirement: A page that follows does not change the session
A page that is told of a change SHALL read the session and SHALL NOT start a
detection or make any other change on its own. Several changes that arrive while
it reads SHALL be read once more, not once each.

#### Scenario: A script changes a parameter
- **WHEN** the script sets a parameter, which drops the lines
- **THEN** the page shows the parameter's value and no lines, until the script
  or the person detects

#### Scenario: Many changes at once
- **WHEN** the script makes fifty changes in a row
- **THEN** the page ends on the last state after far fewer readings

### Requirement: A script waits while its session is looked at
`lsfm_analyzer.server.show` SHALL serve a session, print the page's address,
open a browser unless told not to, and return when it is interrupted, with the
server closed. It SHALL put the token on no command line.

#### Scenario: A script shows its session
- **WHEN** a script calls `show` and the person presses Ctrl+C after working on
  the page
- **THEN** the script goes on, and its session holds what was done

### Requirement: Results are written by the session
A session SHALL write its lines as CSV with the columns
`x1,y1,x2,y2,normal_x,normal_y`, every number with all of its digits, and two
sets of matches as LaTeX tables as the application's Ground Truth Inspector
writes them, with a file's image name printed as text. The front ends SHALL save
what the session writes.

#### Scenario: The page and a script save the same CSV
- **WHEN** lines are saved on the page and `csv()` is called on the session
- **THEN** both give the same text

#### Scenario: A name with markup
- **WHEN** the image name of the ground truth holds `\input{x}`
- **THEN** the LaTeX prints it and reads nothing into it
