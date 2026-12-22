# Proposal

## Why

`LineGraph` knows which segments meet and where, but nothing uses it yet. Its
junctions are measured on painted rectangles only, so nobody knows how good they
are on photos. And segments are still matched by the look of their own
surroundings (LBD) alone, which confuses the many edges of a facade that look
alike. A reconstruction needs both: junctions it can trust, and matches that
hold where the texture repeats.

## What Changes

- `lsfm.synthetic` gains `annotated_junctions` (the junctions a set of annotated
  segments implies), `line_correspondences` (which segments of two images show
  the same line under a homography) and `evaluate_ranked_matches` (average
  precision, best F1 and precision of the 30 best of a ranked list of matches).
- `junction_benchmark` scores `LineGraph`'s junctions on the Wireframe and York
  Urban photos and on rendered scenes with known corners, beside the score that
  randomly placed junctions would get.
- `lfd/LineGraphDescriptor.hpp`: describes a segment by the segments around it:
  in which direction and distance they lie and how they are turned against it.
- `lfd/LineGraphMatcher.hpp`: matches the segments of two graphs. Candidates come
  from an appearance descriptor such as LBD plus the graph descriptor; each then
  gains support from neighbors whose own candidates fit the same turn and
  offset. Junctions whose segments match are matched too.
- `le_lfd` gains both, taking and returning NumPy arrays.
- `line_graph_benchmark` compares LBD alone, LBD with the graph descriptor and the
  graph matcher on HPatches and on rendered views with parallax.

Non-goals: learned descriptors, a match verified by a camera model, any change to
what the detectors, `LineGraph` or LBD return, and the use in a reconstruction.

## Question

Does matching segments together with their surroundings beat LBD alone on
photos? The answer counts as yes when, on the ten HPatches building sequences the
LBD benchmark uses, with the same segments and the same LBD descriptors for both,
the mean average precision rises by at least 0.15, no difficulty level loses, and
rendered views with parallax gain too. The settings are chosen on other HPatches
sequences and stay fixed for the comparison.

How good the junctions are on photos is measured, not judged: the annotations
mark only the lines people found important, so precision against them is a lower
bound, and no published figure uses the same junctions.

## Impact

- Code: `libs/lfd/include/lfd/`, `libs/lfd/tests/`, `libs/lfd/python/`,
  `python/lsfm/synthetic/`, `evaluation/python/`.
- No new dependency; the headers are part of the MIT core. The photo sets are
  downloaded by the existing setup scripts and never committed.
- Documents made stale: `libs/lfd/README.md`, `libs/lfd/python/README.md`,
  `libs/lsd/README.md` (where the graph is measured), `evaluation/python/README.md`,
  `docs/internal/backlog.md` (both open items of the line graph).
- Lister terms: `lbd_benchmark`, `evaluate_junctions`, `LineGraph`

## Decisions

- Neighbors are the nearest segments, not only those that share a node. On the
  photos used for tuning, only 16 % of the segments seen in both images have a
  neighbor that shares a node with them in both; 96 % have one among their 8
  nearest. Matching over shared nodes alone raised the average precision from
  0.33 to 0.36, over near segments to 0.51.
- Node types and the angles at a node are not part of the descriptor, although
  that was the first idea: added to LBD they lowered the average precision from
  0.33 to 0.29, because a junction found in one image is too often missing in the
  other. Beside near neighbors, shared nodes changed nothing (0.675 and 0.674),
  so the matcher leaves them out.
- The graph gives each segment its direction, from dark to bright, so that a turn
  between two segments is unambiguous over the full circle.
- Matching junctions by their matched segments is part of the matcher: a
  reconstruction wants points seen in several views, and they come for free.
- The matcher takes the appearance descriptors as a matrix, one row per segment,
  so that any descriptor compared by its Euclidean distance works, not LBD only.
- Settings were tuned on the 13 viewpoint sequences at every fourth place among
  those outside the LBD benchmark; results hardly depend on any of them.
- Profile balanced: a new algorithm across C++, bindings and evaluation, whose
  design a prototype has already settled.
