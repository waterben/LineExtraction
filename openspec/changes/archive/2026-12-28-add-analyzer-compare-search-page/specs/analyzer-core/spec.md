# Spec Delta

## ADDED Requirements

### Requirement: Edge segments are a layer
A session SHALL list the layer `edge_segments` for a detector that links edge pixels into segments before it fits lines, with the segment's index at each pixel and -1 outside every segment.

#### Scenario: The segments of a linking detector
- **WHEN** the layer is asked for after a detection of such a detector
- **THEN** it equals the detector's segment map

#### Scenario: A detector that links nothing
- **WHEN** the detector has no segment map
- **THEN** the layer is not listed

### Requirement: Connected lines are given as a graph
A session SHALL answer which of its current lines are connected, with the settings `le_lsd.LineGraphBuilder` has by default: the position and type of each node, and per line at a node the node and the point of the line that belongs to it.

#### Scenario: The graph of a detection
- **WHEN** the graph is asked for after a detection
- **THEN** it has the builder's nodes and each link ends on its line

#### Scenario: Lines that were edited
- **WHEN** a step has changed the lines
- **THEN** the graph is of the changed lines

### Requirement: Long work runs beside the requests
The request interface SHALL run a comparison and a parameter search outside the request that starts them, on forks of the session, SHALL answer their progress and results on request, and SHALL end one on request. A request handler SHALL run at most one of them, ending the one before, and closing the handler SHALL end it. A faulty request to start one SHALL be refused at once and SHALL leave the one that runs.

#### Scenario: A detection while a comparison runs
- **WHEN** a detection is requested while a comparison runs
- **THEN** it is answered before the comparison ends, and the comparison is not changed by it

#### Scenario: A search is cancelled
- **WHEN** a search is cancelled
- **THEN** its state becomes `cancelled` and it answers what it has tried

#### Scenario: The front end is gone
- **WHEN** a connection ends while its job runs
- **THEN** the job ends after the detection that runs

#### Scenario: The image changes during a job
- **WHEN** another image is loaded while a comparison runs
- **THEN** its progress says that it is not of the current image
