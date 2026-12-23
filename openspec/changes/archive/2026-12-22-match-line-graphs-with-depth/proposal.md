# Proposal

## Why

Matching line graphs is measured on photos of flat walls and on one small
rendered scene with depth, where a view has about 13 usable segments. A
reconstruction matches photos of real, deep scenes, so nobody knows yet whether
the gain over LBD alone holds there, or whether the graph descriptor, which
helped on flat walls and not on the rendered scene, is worth keeping on.

`LineGraph` also cannot use the support points of `LsdCC` and `LsdCP`: their
accessors return the wrong ranges, or do not compile.

## What Changes

- `LsdCC` and `LsdCP` derive from `LsdExt`: `lineSupportSegments()` gives one range
  of support points per line segment, and `segments()` the edge chains before the
  split. `LineGraph` uses both, from C++ and from Python.
- `setup_eth3d.sh --depth` also downloads the laser-scanned depth of a scene, and
  `convert_eth3d.py` brings it to the undistorted photos. `cameras.json` lists which
  photos see the same points, and from how different an angle.
- `lsfm.synthetic` gains `transfer_segments`: where the segments of one image lie
  in another, given the depth and pose of both.
- `line_graph_benchmark` scores the four ways to match on ETH3D photos too.

Non-goals: other settings of the matcher or detectors, a match verified by a
camera model, learned descriptors, and new accessors in Python.

## Question

On photos of deep scenes, with the settings chosen earlier on HPatches:

1. Does matching graphs beat LBD alone? Yes when the mean average precision rises
   by at least 0.15 and no level of viewing angle loses.
2. Does the graph descriptor help the matcher? Yes when leaving it out lowers the
   mean average precision, and does so in most scenes.

The pairs are fixed before anything is measured: eight training scenes that show
buildings, rooms or machines, and in each up to five pairs per level of 0 to 10, 10
to 20 and 20 to 30 degrees between the views, spread evenly over all pairs that
share a fifth of their points.

## Impact

- Code: `libs/lsd/include/lsd/`, `libs/lsd/python/`, `libs/lsd/tests/`,
  `python/lsfm/synthetic/`, `tools/scripts/`, `evaluation/python/`,
  `resources/datasets/BUILD.bazel`.
- No new dependency. ETH3D is CC BY-NC-SA 4.0: the script states that before it
  downloads, nothing of it is committed, and only the evaluation reads it.
- C++ callers of `LsdCC::lineDataSegments()` get the pieces after the split instead
  of the chains, and `indexes()` returns a reference. Nothing here used either.
- Documents made stale: `libs/lsd/README.md`, `evaluation/python/README.md`,
  `evaluation/python/reports/line_graph_report.md`, `resources/README.md`,
  `docs/internal/backlog.md`.
- Lister terms: `lineSupportSegments`, `LsdExt`, `setup_eth3d`, `line_graph_benchmark`

## Decisions

- Both parts are one change because they go into one pull request; each has work
  packages, and so commits, of its own.
- The truth comes from the depth of both photos, not from matching 3D lines: ETH3D
  has no lines. A segment counts as unknown, and is left out, where depth is
  missing.
- A point on an edge takes the depth of the nearer side, since an outline belongs to
  what is in front.
- The raw depth, 97 MB per photo, is resampled to the undistorted photo at one value
  per 4 x 4 pixels and deleted. The photos are matched at 800 px, an eighth of
  their size.
- Profile balanced: C++, bindings and evaluation, none of it hard.
