# Proposal

## Why

`LineGraphMatcher` finds the support of a segment pair among the segments
around it. Where those look alike, or where few of them are found again in the
other image, it cannot tell the pair apart. A point matcher knows many places
that both images show, and such a place does not depend on any segment.

## What Changes

- `LineGraphMatcher::match` optionally takes matched points of the two images.
  A segment pair gains support from the points beside it, and the points add
  candidates that the descriptors alone would leave out.
- Four options control it: `point_neighbors`, `point_candidates`,
  `point_weight` and `point_temperature`.
- The Python binding takes the points as two arrays.
- The line graph benchmark writes the photos of its pairs and reads matched
  points back, and the report records the gain.

Non-goals: no point matcher and no model weights in this repository, and no
points in `LineGraphDescriptor` or in the graph builder.

## Capabilities

### New Capabilities
- `lfd-line-graph-matching`: how matched points change line graph matching

### Modified Capabilities
- none

## Impact

- `libs/lfd/`: `LineGraphMatcher.hpp`, its binding, C++ and Python tests,
  benchmark and both READMEs
- `evaluation/python/`: the line graph benchmark, a test of its point files,
  the report and the README
- `openspec/config.yaml`: the `lfd-` prefix for this library's capabilities
- No new dependency. The call without points is unchanged in its results.
- Lister terms: `LineGraphMatcher`, `line_graph_benchmark`
- Stays accurate: `docs/BAZEL.md`, which only names the benchmark target

## Decisions

- The points come from the caller, so the core needs no model and no license of
  one. `lsfm` matches segments; which point matcher runs is the application's
  choice.
- A point is a fixed neighbor: it supports a pair when it lies at the same
  place beside both segments, with the tolerance that neighbor segments have.
  It takes no part in the iterations.
- Points add `point_candidates` candidates per segment. Without them the gain
  on ETH3D is smaller (AP 0.607 against 0.630).
- A pair with points is ranked with its own temperature, since the support of
  points and segments is larger than that of segments alone.
- The defaults were chosen on the 50 HPatches pairs of the benchmark and fixed
  before ETH3D was scored.
- The benchmark reads points from files, so that it stays free of a model. Its
  photos and matches are never committed.
- The matcher was built and measured before this record was written, to decide
  whether the idea is worth keeping: it had to bring at least as much on ETH3D
  as a learned line descriptor.
- Profile balanced: one contained C++ addition with tests of each behavior.
