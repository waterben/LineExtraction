# Spec Delta

## MODIFIED Requirements

### Requirement: A notebook shows the analyzer
The package SHALL provide a widget that runs the front end against a session in
the kernel, so that lines, parameters and the selected line are Python values in
the next cell. It SHALL need no server and no network port. The selected line
SHALL stay selected through a change that keeps the number of lines and was
made in a view, and SHALL be none once the lines are others. After a change
from Python the views SHALL show what the session holds, without `refresh` and
without detecting. A selected line SHALL also stay through a change from Python
that keeps the number of lines. `refresh` SHALL still make the views read the
session anew, detecting where it holds no lines.

#### Scenario: A change in the widget is seen in Python
- **WHEN** the front end sends a parameter change and a detection to the widget
- **THEN** the widget's session holds the value and the lines

#### Scenario: A selected line is seen in Python
- **WHEN** a line is selected in the front end
- **THEN** the widget's `selected` attribute holds its index

#### Scenario: An edit keeps the selection
- **WHEN** the selected line is moved in a view
- **THEN** `selected` still holds its index and `lines` holds the moved line

#### Scenario: A detection drops the selection
- **WHEN** a detection replaces the lines
- **THEN** `selected` is -1

#### Scenario: A change from Python in a running JupyterLab
- **WHEN** a cell changes the widget's session after the widget was displayed
- **THEN** the displayed widget shows the change

#### Scenario: A tool run from Python is shown
- **WHEN** Python runs a tool on the widget's session
- **THEN** the views show the tool's lines and its step is still listed
