# analyzer-views Specification

## Purpose
Single parts of the analyzer's front end show and change a session or numbers,
in a page of one's own or in a notebook.

## Requirements

### Requirement: Views of one session share it
The script of the front end SHALL define the elements `lsfm-session`,
`lsfm-lines` and `lsfm-surface`. The views inside one `lsfm-session` SHALL use
its one connection and session, SHALL detect once between them where the session
has an image and no lines, and SHALL share the selected line. A view that is told
of a change of the session SHALL read it and SHALL NOT detect or change anything
on its own. A refresh of a notebook view SHALL also detect where the session has
no lines. A dragged line SHALL be a step of the session.

#### Scenario: A line is selected in one view
- **WHEN** a line is clicked in the view of the lines
- **THEN** the surface view shows the surface of that line, the page hears
  `lsfm-select`, and the session was asked to detect once

#### Scenario: A script changes the session
- **WHEN** a script moves the selected line of a session that the server holds
- **THEN** both views show the moved line and the selection stays

#### Scenario: The lines are dropped
- **WHEN** a script changes a parameter
- **THEN** the views show no lines and no selection, and no view detects

### Requirement: A view takes numbers without a session
A view SHALL show what its `data` property holds, an image and lines, or a
square grid of a surface, and SHALL send no request for it.

#### Scenario: A page hands over numbers
- **WHEN** a page sets the `data` of a view of the lines and of a surface view
  that are inside no `lsfm-session`
- **THEN** the views draw them and nothing is sent to a server

### Requirement: A notebook shows single views
The package SHALL provide `LineView` and `SurfaceView` in
`lsfm_analyzer.views`, each on a session or on numbers. A view made with
`follow` SHALL show the selected line of the view it follows, and the other way
around, and SHALL be refused for a view of another session.

#### Scenario: A follower
- **WHEN** a line is selected in a `LineView` and a `SurfaceView` follows it
- **THEN** the surface view's selected line is the same

#### Scenario: An image and lines of one's own
- **WHEN** a `LineView` is made of an image and lines without a session
- **THEN** it shows them, and a saved output has a picture of them

### Requirement: A lost graphics context is made again
A view of the lines that loses its graphics context SHALL show what it showed
again in a new context once it is in sight or the pointer enters it, without a
request to the session.

#### Scenario: A browser takes a context away
- **WHEN** the context of a view in sight is lost
- **THEN** the view draws the image and the lines again

### Requirement: A view shows the profile of a line
The script of the front end SHALL define the element `lsfm-profile`, and
`lsfm_analyzer.views` SHALL provide `ProfileView`. It SHALL show mean and
deviation across the selected line of its session, and in full also the values
along the line and the cross-section at one position, which the views of the
lines SHALL mark. It SHALL also show numbers that are handed to it, without a
session.

#### Scenario: The profile follows the selection
- **WHEN** a line is clicked in the view of the lines beside a profile view
- **THEN** the profile view shows the mean that `Session.profile` gives for it

#### Scenario: The full profile marks its place
- **WHEN** the full profile is asked for
- **THEN** the values along the line are drawn, the view of the lines marks the
  cross-section, and moving its position states another value

#### Scenario: Numbers of one's own
- **WHEN** offsets, mean and deviation are handed to a profile view
- **THEN** it draws them and sends no request

#### Scenario: In a notebook
- **WHEN** a `ProfileView` follows a `LineView` and the full profile is shown
- **THEN** the mark of the cross-section is the same in both

### Requirement: A panel changes the session
The script of the front end SHALL define the elements `lsfm-table`,
`lsfm-detector`, `lsfm-tools` and `lsfm-evaluation`, and `lsfm_analyzer.views`
SHALL provide `LineTable`, `DetectorPanel`, `ToolPanel` and `EvaluationView`.
They SHALL share the session and the selected line with the other parts. A
change in the detector's panel SHALL detect again, a run of a tool SHALL be a
step that can be taken back, and a tool panel SHALL show only the named tools
and report a name the session has none of. A tool panel SHALL show what a tool
shows, and the views of the lines that share its session SHALL draw its marks. The table SHALL also show lines that
are handed to it, without a session.

#### Scenario: One tool alone
- **WHEN** a tool panel is made for one tool and the tool is run
- **THEN** the panel shows only that tool, the step is in the session, and
  `Undo` takes it back

#### Scenario: A tool shows data
- **WHEN** a tool that returns a table and marks is run in a tool panel
- **THEN** the panel shows the table and the lines beside it draw the marks

#### Scenario: A detector setting is changed
- **WHEN** a parameter is set in the detector's panel
- **THEN** the session has it, detects again, and the other parts show the lines

#### Scenario: Evaluation is drawn in the lines
- **WHEN** ground truth is loaded in the evaluation panel and evaluated
- **THEN** the views of the lines that share its session draw the truth lines
  and color their lines by the scores

### Requirement: A part is used in an application of one's own
The examples SHALL hold a web app and a notebook made of the parts.

#### Scenario: The example web app
- **WHEN** the example web app serves a session
- **THEN** its page shows the lines, the panels and the surface of that session
