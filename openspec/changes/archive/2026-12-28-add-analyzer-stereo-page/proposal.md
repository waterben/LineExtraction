# Proposal

## Why

`lsfm_analyzer.Pair` matches the lines of two pictures and makes 3D lines of
them, but only a script reaches it. The web app and the notebook show one
picture.

## What Changes

- **Requests.** A request on one picture takes a `side`; new requests match,
  edit matches, set the calibration, reconstruct and export.
- **Server and widget.** A served pair, its page `/pair`, and notices that name
  the side or the pair.
- **Page.** The elements `lsfm-matches` and `lsfm-lines3d`, the `side`
  attribute of the other elements, and links between the two pages.
- **Notebook.** `MatchesView` and `Lines3DView`.

Non-goals:

- The command line starting with two pictures.
- Rectifying a pair, estimating a calibration, or more than two pictures.

## Capabilities

### New Capabilities
- none

### Modified Capabilities
- `analyzer-stereo`: a pair is shown and worked on in a browser and a notebook

## Impact

- `python/lsfm_analyzer/`: `protocol.py`, `server.py`, `widget.py`,
  `views.py`, `web/`, `static/`, `BUILD.bazel`, tests, `README.md`
- `docs/`: ADR 0110, `since-the-thesis.md`, `concepts/stereo-lines.md`,
  `results/stereo-lines.md`
- No new dependency.
- Documents made stale: `python/lsfm_analyzer/README.md`
- Lister terms: `lsfm_analyzer`, `MatchesView`, `Lines3DView`

## Interfaces

- 1.1: `RequestHandler(session, pair=None)`; the `side` field; `matches`,
  `match`, `set_matches`, `set_calibration`, `reconstruct`, `export`.
- 1.2: `BackgroundServer(..., pair=None)`, `show(..., pair=None)`, `/pair`.
- 2.1: `lsfm-matches`, `lsfm-lines3d`, `side`.
- 2.2: `MatchesView(pair, follow=None, height=520)`,
  `Lines3DView(pair, follow=None, height=480)`.

## Decisions

- A request names its side; the page's parts for one picture work on a side
  unchanged ([ADR 0110](../../../../docs/adr/0110-analyzer-pair-page.md)).
- The pair has a page of its own rather than a mode of the one-picture page.
- The 3D lines are drawn on a 2D canvas: a few thousand lines need no WebGL,
  and a browser gives out only so many WebGL contexts.
- A click selects a line and its partner; joining two lines is a second step.
