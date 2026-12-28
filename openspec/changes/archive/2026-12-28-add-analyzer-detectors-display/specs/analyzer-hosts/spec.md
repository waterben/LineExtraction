## ADDED Requirements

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
