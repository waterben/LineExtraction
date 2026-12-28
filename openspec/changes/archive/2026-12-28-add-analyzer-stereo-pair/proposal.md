# Proposal

## Why

The Qt Line Analyzer and the web app show one picture. The library matches the
lines of two pictures and triangulates them, but nothing puts that together for
a user: an analyzer session holds one picture, and the existing stereo helper of
`lsfm` named the wrong left line in most of its matches.

## What Changes

- **A pair.** `lsfm_analyzer.Pair` holds a session per picture and the matches,
  the calibration and the 3D lines between them.
- **Matchers.** Four of the library's matchers, each with declared values:
  `lbd`, `pairwise`, `graph` and `stereo`. Matches can be edited by hand.
- **3D lines.** `Calibration` for rectified, Middlebury and general pairs, and
  a triangulation that says why a match has no line. CSV and OBJ export.
- **Bindings.** `le_lfd.PairwiseLineMatcher`.
- **Fix.** `reconstruct_lines_stereo` takes a match's left line from the match.
- **Report.** The matchers and 3D lines scored on the Middlebury training
  scenes.

Non-goals:

- Requests, the web server, the widget and the page. This change is the Python
  side alone.
- Rectifying a pair, estimating a calibration or a pose, or more than two
  pictures.
- A change of a matcher of the library.

## Capabilities

### New Capabilities
- `analyzer-stereo`: two pictures of one scene, their matched lines and 3D lines

### Modified Capabilities
- none

## Impact

- `python/lsfm_analyzer/`: new `pair.py`, `tools.py` (`segment_of` gives either
  segment type), `__init__.py`, `BUILD.bazel`, tests, `README.md`
- `python/lsfm/`: `data.py` (`parse_middlebury_calibration`),
  `reconstruction.py`, a test
- `libs/lfd/`: the binding of `PairwiseLineMatcher`, its test, READMEs
- `libs/geometry/`: `StereoPlane` segments no longer refuse level image lines, a
  float warning in `plane.hpp`, the binding `points_from_pixels`, tests,
  READMEs
- `evaluation/python/`: `tools/stereo_lines_report.py`, its report under `docs/results/`, a concept page,
  `BUILD.bazel`, `README.md`
- `docs/adr/`: a record that a pair is two sessions
- No new dependency. Everything new is MIT and reaches no contrib code. No data
  of Middlebury is committed.
- Documents made stale: `python/lsfm_analyzer/README.md`,
  `libs/lfd/python/README.md`, `libs/lfd/README.md`,
  `evaluation/python/README.md`
- Lister terms: `lsfm_analyzer`, `PairwiseLineMatcher`,
  `reconstruct_lines_stereo`

## Interfaces

What each task builds, by its number in `tasks.md`.

- 1.1: `le_lfd.PairwiseLineMatcher().match(left, right, dsc_left, dsc_right,
  candidates)`.
- 1.2: `reconstruct_lines_stereo`, unchanged in its signature.
- 2.1: `Pair(detector, preset_file=None)` with `left`, `right`, `lock`,
  `revision`, `subscribe`, `detect`, `matchers`, `match(matcher, **values)`,
  `matches`, `set_matches`, `add_match`, `remove_match`, `matches_csv`;
  `LineMatches(pairs, distances, matcher)`.
- 2.2: `Calibration(left, right, width=0, height=0)` with `rectified` and
  `middlebury`; `Pair.set_calibration`, `reconstruct(min_angle=5)`, `lines3d`,
  `lines3d_csv`, `lines3d_obj`; `Lines3D(segments, matches, skipped)`.

## Decisions

- A pair is two whole sessions, not one session with two pictures
  ([ADR 0108](../../../docs/adr/0108-analyzer-stereo-pair.md)).
- Matching runs without the lock and fails if the lines changed meanwhile.
- Each line is in one match at most, whichever matcher made it.
- `lbd` is the default matcher: it assumes nothing about the two pictures.
  `stereo` scored higher on rectified pairs.
- A match along the epipolar line gets no 3D line rather than a wrong one.
- The defaults were chosen on the scenes of the report, which says so.
- Profile balanced: Python over library matchers and triangulation.
