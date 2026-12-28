# Spec Delta

## ADDED Requirements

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
