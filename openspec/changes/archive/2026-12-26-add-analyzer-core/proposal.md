# Proposal

## Why

The Line Analyzer is a Qt application, so it runs neither in a notebook nor
inside another tool. A web version needs one core that holds an analyzer's
state and answers a front end, whatever hosts it. The bindings can now hand a
detection result over quickly; nothing keeps that state or answers for it.

## What Changes

- A new Python package, `lsfm_analyzer`, under `python/`: one session per open
  analyzer with its image, preprocessing, detector, parameters, presets, lines
  and image layers, usable from a script.
- A request interface on top of the session: a small header and binary buffers
  in, the same out. A later adapter carries it over a notebook widget or a
  WebSocket.
- `le_imgproc` gains a function that maps a layer of any number type to 8 bit
  and returns the range it mapped from.

Not in this change: a front end, a server, a wheel, the detector profile
sliders, line editing and the tools of later steps.

## Capabilities

### New Capabilities

- `analyzer-core`: the state of one analyzer session and the requests it answers.

### Modified Capabilities

None.

## Impact

- New: `python/lsfm_analyzer/`, an architecture decision record under `docs/adr/`.
- Changed: `libs/imgproc/python/` (the display function), `openspec/config.yaml`
  (the `analyzer-` spec prefix), `docs/internal/backlog.md` (the step leaves it).
- No new dependency: `numpy` and `Pillow` are requirements of the `lsfm` wheel
  already.
- Documents made stale: `libs/imgproc/python/README.md`, updated with the
  function.
- Lister terms: `lsfm_analyzer`, `to_display`

## Decisions

- Name and place: `python/lsfm_analyzer/`, apart from `lsfm`, so that `lsfm`
  never takes a web dependency.
- Detectors: the seven of `le_lsd` in double precision, which is what the Qt
  application uses. Nothing from `le_lsd_contrib` is imported.
- Preprocessing runs the `le_imgproc` operators, not OpenCV from Python.
- Everything the session hands out is its own copy, because the arrays of the
  bindings point into detector memory that the next detection overwrites.
- A newer detection request replaces one that still waits. A running detection
  is not stopped: the detectors offer no way to.
- The request interface is what every host builds on: recorded in an ADR.
- Speed: at 2 megapixels, lines and one layer add at most a fifth to the bare
  detection. A benchmark module measures it; a test with a time limit would
  fail on a loaded CI machine.
- Profile balanced: a new package with concurrency and a protocol, across two
  components.
