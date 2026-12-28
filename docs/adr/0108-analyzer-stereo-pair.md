# ADR 0108: A pair of pictures is two sessions of the analyzer and what lies between them

Status: Accepted
Date: 2026-12-28

## Context

Matching lines and making 3D lines of them needs two pictures with their lines,
while a `lsfm_analyzer.Session` holds one. Loading, preprocessing, detection,
parameters, line editing, profiles and ground truth are all part of a session.

Options considered:

- **A session holds two pictures.** Every operation, request and view of a
  session would need to name a side.
- **A second kind of session** with its own loading and detection. It would
  repeat the session and drift from it.
- **A `Pair` that holds two sessions**, and itself only the matches, the
  calibration and the 3D lines.

## Decision

`lsfm_analyzer.Pair` holds a full `Session` for each picture. The pair and both
sessions share one lock. The pair follows the sessions' change notices: matches
name lines by their rows, so they stay while the rows do and are dropped
otherwise, and 3D lines are dropped with any change of a line.

The behavior is specified in
[the stereo spec](../../openspec/specs/analyzer-stereo/spec.md).

## Consequences

- Everything a session offers works on either side without new code.
- A front end of a pair addresses a side and reuses the one-picture requests for
  it; the pair needs requests only for matches, calibration and 3D lines.
- A session that is part of a pair is locked by the pair's lock, which the pair
  sets on it, so a session cannot be moved into a pair after it was shared.
