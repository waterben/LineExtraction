# Proposal

## Why

The detectors return unrelated line segments. Which segments meet, where, and
how certain that point is, is lost, although edge linking and splitting already
know most of it. A graph of line segments gives a matcher topology to compare
and gives a reconstruction points that several lines must pass through.

## What Changes

- `lsd/line_uncertainty.hpp`: the variance of a fitted line (offset and angle),
  estimated from the scatter of its support points.
- `lsd/line_graph.hpp`: `LineGraphBuilder` turns the segments of any detector
  with support points into a `LineGraph`. One directed edge per detected
  segment, linked to the edge chain it was split from; nodes typed as endpoint,
  bend, corner, L, T, Y, X or multi, each with a sub-pixel position and a
  covariance.
- Junctions are validated a contrario: each branch's gradient orientations,
  over the full circle, are tested against chance next to the junction. A
  branch that fails leaves the junction.
- `LineGraph::constraints()` exports validated junctions as flat arrays:
  which lines pass through which image point, with what covariance, and whether
  the junction may come from an occlusion.
- `le_lsd` gains the graph, its options and the export as NumPy arrays;
  `lsfm.synthetic` gains `evaluate_junctions` (precision, recall, position
  error against known junctions).
- The `lsd_graph` example builds and draws the graph; it computed pairwise
  line distances before and built none.

Non-goals, each open in the backlog: precision and recall on the Wireframe
dataset and on rendered scenes, graph descriptors, and graph matching. No
detector changes its output, and no 3D geometry is added.

## Question

Do segments from edge linking carry enough evidence to recover the junctions of
an image, at the precision a reconstruction needs? The answer counts as yes
when, on rendered polygon scenes with known corners, blur and noise, at least
90 % of the validated junctions are real, at least 90 % of the real ones that
stand 10 px or more from the next are found within 2 px, and the reported
covariance agrees with the measured error (mean normalized squared error within
a factor of two of its expectation). Recall over all junctions, close ones
included, is reported beside it.

## Impact

- Code: `libs/lsd/include/lsd/`, `libs/lsd/tests/`, `libs/lsd/python/`,
  `python/lsfm/synthetic/`, `examples/lsd/`.
- No new dependency; the headers are part of the MIT core.
- Documents made stale: `libs/lsd/README.md`, `libs/lsd/python/README.md`,
  `examples/lsd/README.md`, `docs/internal/backlog.md` (follow-up items).
- Lister terms: `lsd_graph`, `evaluate_detection`

## Decisions

- The graph lives in `lib_lsd`, next to the detectors whose segments and support
  points it reads; descriptors and matching on it belong to `lib_lfd` later.
- One edge per detected segment, never split at a T or X. Edge `i` is segment
  `i`, so results that index segments keep working. A segment a node lies inside
  is recorded as passing through it.
- A corner joins two pieces of one edge chain; an L joins two chains.
- A node's position is the least-squares point of its lines, weighted by their
  variance, with a weak pull to the segment ends. That one estimate also covers
  free endpoints and shallow bends, where an intersection is ill-conditioned.
- Recall is judged on junctions at least 10 px apart. Edge linking keeps no
  chain below 10 pixels by default, so of two closer junctions one has no
  segment to be found from; that is the detector's limit, not the graph's.
- A bend below the least angle joins its two segments in the graph but is never
  exported: a split straight edge looks the same, and it fixes no point.
- Every T junction is flagged as a possible occlusion: the image alone cannot
  tell a stem that touches the bar from one that passes behind it. The consumer
  decides.
- Profile balanced: new geometry and statistics that need care, no design risk.
