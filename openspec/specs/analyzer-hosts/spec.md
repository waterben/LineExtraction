# analyzer-hosts Specification

## Purpose
The server, the notebook widget, the HTML element and the wheel that carry the
web front end.

## Requirements

### Requirement: The web server is closed to others
The server SHALL listen on the loopback interface only. A WebSocket SHALL be
opened only with the server's token, from the server's own page, from an origin
the user has allowed, or from a client that states no origin, and every HTTP
request SHALL name a loopback host. The server SHALL take an image only as
uploaded bytes and SHALL NOT read a file a client names. The token SHALL NOT be
written to the server's log.

#### Scenario: A request without the token is refused
- **WHEN** a WebSocket is opened with no token or a wrong one
- **THEN** the server refuses it

#### Scenario: Another page is refused
- **WHEN** a WebSocket is opened with the token from an origin that is not
  allowed, or an HTTP request names a foreign host
- **THEN** the server refuses it

#### Scenario: A request is answered over the WebSocket
- **WHEN** a client uploads an image and asks to detect
- **THEN** the answer is a text header followed by one binary message per array,
  uncompressed

### Requirement: Another page can embed the front end
The front end SHALL be an HTML element that connects to a server by address, and
SHALL tell the page about a selected line and a finished detection by events.

#### Scenario: A page from another address embeds it
- **WHEN** a page from an allowed origin loads the script from the server and
  places the element with the server's address
- **THEN** the element detects, and the page receives an event when a line is
  selected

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

### Requirement: A saved notebook shows a picture
The widget's displayed output SHALL include a still picture of the image and its
lines, for a reader without a kernel.

#### Scenario: The output holds a picture
- **WHEN** a widget with a detected image is displayed
- **THEN** its output has a PNG of the image with the lines beside the widget
  view

### Requirement: The analyzer installs as a wheel
A wheel `lsfm-analyzer` under the MIT license SHALL hold the package, the front
end and the presets, require the `lsfm` wheel of the same version, and add the
command `lsfm-analyzer` that starts the server. It SHALL contain no contrib and
no GPL code, and the license check SHALL cover it.

#### Scenario: An installed wheel works on its own
- **WHEN** `lsfm` and `lsfm-analyzer` are installed into an empty environment
  and a preset is applied to an image
- **THEN** it takes effect and the command serves the page

### Requirement: The web server offers installed detectors
The web server SHALL add to each session the detectors that installed packages declare as entry points of the group `lsfm_analyzer.detectors`, SHALL leave out and log one that cannot be added, and SHALL NOT add a detector on a request.

#### Scenario: A declared detector is offered
- **WHEN** an installed package declares a detector and a client connects
- **THEN** the detector is among the session's detectors

#### Scenario: A broken declaration
- **WHEN** a declared detector cannot be imported
- **THEN** the server logs its name and serves the other detectors

### Requirement: The contrib wheel declares its detectors
The wheel `lsfm-contrib` SHALL declare `LsdFGioi`, `LsdEDLZ` and `LsdEL SUSAN` as detectors of the analyzer, and SHALL keep SUSAN in an extension module that is not linked with the AGPL code. The MIT wheels SHALL hold none of the three.

#### Scenario: The wheel is read
- **WHEN** the built `lsfm-contrib` wheel is inspected
- **THEN** its entry points name the three detectors, and each named class can be imported from a module in it
