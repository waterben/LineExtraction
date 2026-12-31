# analyzer-comparison Specification

## Purpose
Compares detectors on the image of one analyzer session: what each finds, how
long it takes and how well it matches ground truth.

## Requirements

### Requirement: A further session reads the same image
A session SHALL give further sessions on its prepared image, the same noise
included, with its preprocessing, detectors, values of the chosen detector,
ground truth and preset file, and without lines and steps. Nothing done with a
further session SHALL change the first one.

#### Scenario: A detector is tried while lines are changed
- **WHEN** a further session of a session with changed lines detects with another detector
- **THEN** the lines, steps, detector and values of the first session are as before

#### Scenario: A noisy image
- **WHEN** preprocessing adds noise and two further sessions detect with the same detector and values
- **THEN** both give the lines the first session gives

### Requirement: Several detectors are compared on one image
`compare` SHALL run each candidate, a detector with an optional preset and
values, on the prepared image and give its lines, their total length, the
parameters used and the shortest detection time, in the order of the
candidates, without changing the session. Every candidate SHALL read the image,
values and ground truth the session had when the comparison began. With chosen ground truth it SHALL add
the scores of the session's evaluation and those by length. A candidate that
fails SHALL have an entry that says why, and the others SHALL still run.

#### Scenario: Two detectors with ground truth
- **WHEN** two detectors are compared on an image with chosen ground truth
- **THEN** each entry holds lines, a time and both scores

#### Scenario: A detector that needs color on a gray image
- **WHEN** the candidates hold a color detector and another one
- **THEN** the first entry says it needs color and the second holds lines

### Requirement: A comparison reports progress and ends on request
`compare` SHALL report each finished candidate with the number done and the
number of all, and SHALL ask before each candidate and each repeated run
whether to end. It SHALL refuse more than 100 runs of a candidate.

#### Scenario: Cancelled after the first candidate
- **WHEN** the caller asks to end after the first of two candidates
- **THEN** the one entry is returned

### Requirement: Lines are scored by the length they share with truth lines
The package SHALL give precision, recall and F1 of
`le_algorithm.CoverageMeasure` and the lengths of both sets, and SHALL refuse
rows that are not finite, tolerances out of range and more than 20,000,000
pairs.

#### Scenario: Half of a truth line is found
- **WHEN** one line covers half of the only truth line
- **THEN** precision is 1 and recall 0.5
