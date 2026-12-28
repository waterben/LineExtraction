# lfd-line-graph-matching Specification

## Purpose
How `LineGraphMatcher` uses points that a point matcher found in both images, beside the segments of the two line graphs.

## Requirements

### Requirement: Matched points support segment pairs
Given matched points, the matcher SHALL raise the support of a segment pair by the points that lie at the same place beside both segments, and SHALL NOT raise it by a point that lies elsewhere.

#### Scenario: Surroundings repeat
- **WHEN** two groups of segments look alike in their appearance and in their surroundings, and matched points lie beside one of them
- **THEN** the segments are matched to the group whose points they share

#### Scenario: A point is out of place
- **WHEN** a matched point lies at another place beside the second segment than beside the first
- **THEN** it adds no support to the pair

### Requirement: Matched points add candidates
For each segment the matcher SHALL also consider the segments of the other image that the matched points speak for most, up to `point_candidates`, though their descriptors alone would not select them.

#### Scenario: The right partner looks unlike
- **WHEN** a segment's partner is not among its nearest descriptors and the matched points speak for it
- **THEN** the two are matched

### Requirement: Matching without points is unchanged
Without points, or with `point_weight` of 0, the matcher SHALL give the same matches and distances as matching the two images alone.

#### Scenario: Points are turned off
- **WHEN** points are passed to a matcher whose `point_weight` is 0
- **THEN** matches and distances equal those without points

### Requirement: Points are accepted from Python
`le_lfd` SHALL accept the points as two arrays of shape (N, 2) with one row for each match, and SHALL reject one array without the other or arrays of different length.

#### Scenario: Points of one image only
- **WHEN** a script passes `points_a` without `points_b`
- **THEN** the call raises an error

### Requirement: The benchmark scores matching with points
The line graph benchmark SHALL write the photos of its pairs on request, and SHALL score matching with points for the pairs that have a point file, showing that row only for a set in which every pair has one.

#### Scenario: Some pairs have no points
- **WHEN** one pair of a set has no point file
- **THEN** the table of the set has no row for matching with points
