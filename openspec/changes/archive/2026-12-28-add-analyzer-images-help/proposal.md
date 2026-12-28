# Proposal

## Why

The Qt Line Analyzer offers test images and two examples with ground truth,
chooses how an image is scaled, sets parameters back to their defaults, shows
more about a line and explains its tools. The web app does none of this.

## What Changes

- **Examples** load by name, two with their ground truth.
- **Scaling** takes an interpolation.
- **Parameters** go back to a new detector's values.
- **The line table** shows the ends or the geometry of each line.
- **A help section** states what each part of the page does.

Non-goals:

- Reading image files by a path the page sends.
- Shipping the photos among the test images in the wheel.

## Capabilities

### Modified Capabilities
- `analyzer-viewer`: examples are loaded, scaling is chosen, parameters are
  reset, the table states the geometry and the page explains itself

## Impact

- `python/lsfm_analyzer/`: new `examples.py`; `session.py` (`load_example`,
  `reset_parameters`, `Preprocessing.interpolation`), `protocol.py`,
  `BUILD.bazel`, `README.md`, tests
- `python/lsfm_analyzer/web/`: `viewer.ts`, `table.ts`, `detector.ts`, new
  `help.ts`, `static/viewer.js`
- `resources/`: the ground truth of the two synthetic images
- `docs/internal/backlog.md`
- No new dependency.

## Decisions

- Examples are chosen by name from a fixed list, so no path reaches the server.
- The wheel holds only the two synthetic images and their ground truth, which
  are the project's own drawings.
- The ground truth is the edges of the polygons the images are drawn from, the
  shapes of `tools/scripts/generate_example_gt.py`.
- The geometry replaces the ends in the table rather than adding columns, which
  the narrow table has no room for.

## Interfaces

- `Session.load_example(name)`, `Session.reset_parameters()`,
  `set_preprocessing(interpolation=...)`
- Requests `examples`, `load_example`, `reset_parameters`
