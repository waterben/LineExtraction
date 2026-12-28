# Proposal

## Why

The web Line Analyzer can change lines by hand. The Line Analyzer application
also improves a whole result: it optimizes each line's position, joins broken
lines and filters lines by their statistical significance, and shows what
changed. The web version needs the same before it can replace the application.

## What Changes

- Three built-in tools: **Optimize position** (the library's precision
  optimizer, all lines or the selected one), **Join broken lines** (the
  continuity optimizer) and **Filter by significance** (number of false alarms,
  by contrast or by gradient orientation).
- The significance measure of the application is added to the C++ library,
  with a Python binding.
- The continuity optimizer finds its candidates with a search grid instead of
  comparing every pair, with the same result; 10,000 lines took 9 seconds.
  A joined line keeps the side its first line's normal points to.
- The page shows the lines as they were before the last step, on request, and
  repeats the tool steps on a new detection.

## Capabilities

### New Capabilities
- none

### Modified Capabilities
- `analyzer-tools`: the built-in optimizers and filter
- `analyzer-core`: the lines before the last step, and repeating tool steps
- `analyzer-viewer`: comparing with before and repeating steps

## Impact

- `libs/algorithm/`: a new header for the line significance, the continuity
  optimizer's candidate search, their C++ tests and bindings
- `python/lsfm_analyzer/`: `tools.py`, `session.py`, `protocol.py`,
  `web/viewer.ts` and `static/viewer.js`, tests, `README.md`
- The application's Continuity Optimizer uses the changed library class, so
  the normals it returns, and with them the order of the end points, now keep
  the first line's side
- No new dependency; `lib_algorithm` gains a dependency on `lib_edge`, both MIT
- Documents: `libs/algorithm/README.md`, `python/lsfm_analyzer/README.md`,
  `docs/internal/backlog.md`
- Lister terms: `LineContinuityOptimizer`, `lsfm_analyzer`, `AnalyzerWidget`

## Decisions

- The significance is computed in the library after the application's method,
  with the logarithm taken term by term so that it stays finite. It differs
  where the application's values are off: the share of pixels at least as
  strong counts non-zero pixels only, so it is at most 1; a pixel with
  gx = gy = 0 is not aligned; and tau must be above 0. The application keeps
  its own copy, so the two can give different values. Its two orientation
  variants give the same number, so one is offered.
- The tools are built in and run as every tool does, so they are steps with
  undo and appear in the script.
- Only tool steps that do not name a line are repeated on a new detection,
  since a line's number means another line there.
- Profile balanced: a contained C++ addition with characterization tests and
  an established Python and front-end design.
