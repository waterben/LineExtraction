## ADDED Requirements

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
