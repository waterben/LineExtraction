# analyzer-parameter-search Specification

## Purpose
Searches the parameters of a detector against ground truth, to find the best
settings for the user's images.

## Requirements

### Requirement: Parameters are searched against ground truth
`search_parameters` SHALL try the configurations that `le_algorithm`'s random or
grid strategy makes of a space, score each with `ParamOptimizer` by end points
or by length on the session's image and chosen ground truth, or on given images
with truth lines, and give them with the best first. Parameters outside of the
space SHALL keep the session's values. The session's own values SHALL be scored
too, as the baseline of the result. The session SHALL change only when the
result is applied to it.

#### Scenario: One of two settings finds the lines
- **WHEN** a grid search tries a small and a very large smallest edge length
- **THEN** the small one comes first and the session is unchanged

#### Scenario: Several images
- **WHEN** a search runs on two images of which one holds the truth lines
- **THEN** a configuration scores the mean of both

### Requirement: A search reports progress and ends on request
A search SHALL report each configuration with the number done, the number of
all and the best score, and SHALL ask before each detection whether to end. A
configuration that did not run on every image SHALL not be in the result, and
the result SHALL say that the search was cancelled.

#### Scenario: Cancelled between two images
- **WHEN** the caller asks to end after the first image of the second configuration
- **THEN** only the first configuration is in the result

### Requirement: A refused configuration does not end a search
A configuration the detector or a measure refuses SHALL be counted and left
out, and the result SHALL give the first reason.

#### Scenario: A value out of the detector's range
- **WHEN** one of two configurations sets a negative edge length
- **THEN** the search gives the other one and counts one failure

### Requirement: Search spaces have one source and bounds
The default spaces SHALL come from `resources/presets/lsd_search_spaces.json`,
which the preset optimizer reads and the `lsfm-analyzer` wheel holds. A search
SHALL refuse a space that does not fit the detector's parameters and more than
100,000 configurations, and SHALL ask for a space where a detector has no
default one.

#### Scenario: A grid too large
- **WHEN** a grid search would take more than 100,000 configurations
- **THEN** it is refused before a detection

#### Scenario: An added detector
- **WHEN** an added detector of an unknown name is searched without a space
- **THEN** the search says that a space has to be given
