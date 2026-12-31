## MODIFIED Requirements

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
