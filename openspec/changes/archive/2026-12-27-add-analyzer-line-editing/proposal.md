# Proposal

## Why

The web Line Analyzer detects, tunes and inspects, but a line cannot be
changed. The Line Analyzer application moves, rotates and lengthens a selected
line, flips all lines, and takes extensions. The web version needs the same
before it can replace the application, and the later steps (optimizers, 3D
surface, further detectors, evaluation) all build on changing lines and on
tools.

## What Changes

- A session changes a line: shift along its normal, rotate about its center,
  move its ends, or set its end points. Each change is a step that can be
  undone. A new detection starts over.
- The page gets a Lines tab: sliders and numbers for the selected line with
  Keep and Reset, dragging its ends or the whole line in the image, flip
  normals, flip direction, the list of steps with Undo, saving the lines as
  CSV, and the Python script that repeats the session.
- Tools: a Python class with a name, described values and a `run` function
  that reads the lines and returns new ones. Flip normals and flip direction
  are tools. A notebook adds its own with `add_tool`, an installed package is
  found by the web server, and the page draws a tool's controls in a Tools tab.

## Capabilities

### New Capabilities
- `analyzer-tools`: how a tool is written, added, run and shown

### Modified Capabilities
- `analyzer-core`: lines are changed in steps that can be undone, the session
  writes a script of them, and the profile can be asked for a moved line
- `analyzer-viewer`: a selected line is edited in the front end, steps are
  undone, lines are saved as CSV
- `analyzer-hosts`: the notebook's selection stays through an edit

## Impact

- `python/lsfm_analyzer/`: `session.py`, a new `tools.py`, `protocol.py`,
  `widget.py`, `server.py`, `web/viewer.ts` and the compiled
  `static/viewer.js`, `static/index.html`, `BUILD.bazel`, `README.md`, tests
- `python/BUILD.bazel`: the wheel gains the new module
- No new dependency, no C++ change, no change to the `lsfm` wheel
- Documents that name the analyzer: `python/lsfm_analyzer/README.md`,
  `docs/adr/README.md`, `docs/internal/backlog.md`; `README.md`,
  `docs/BAZEL.md`, `docs/JUPYTER.md`, `docs/LICENSES.md`,
  `docs/development/ci.md` and `examples/README.md` describe building and
  opening it, which does not change
- Lister terms: `AnalyzerWidget`, `lsfm_analyzer`, `lsfm-analyzer`

## Decisions

- The session, not the page, holds the steps and computes every moved line, so
  a script, a notebook and the page get the same result.
- A step keeps the lines it replaced. The last 50 steps can be undone; the
  script holds all of them.
- A change to the image, preprocessing, detector or a parameter drops lines
  and steps, as it drops lines today. Running earlier steps again on a new
  detection is not part of this change.
- A move keeps the order of the Line Analyzer application: shift, rotate about
  the center, then the two ends. Flipping the normals also swaps a line's end
  points, as the library's segment does.
- A tool returns data and never draws: [ADR 0102](../../../docs/adr/0102-analyzer-tools.md),
  written by a task here.
- The page builds the CSV from the lines it holds; the session writes the
  script.
- Profile balanced: a few files of one Python package and its front end, an
  established design to extend, tests for every layer.
