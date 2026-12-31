# Proposal

## Why

Neither Line Analyzer says which detector suits an image, or which settings are
best for the reader's data. The library has the pieces: the detectors, a
measure that scores by shared length, and `ParamOptimizer`, which searches
parameter ranges against ground truth. Only scripts for the shipped presets use
them together, and a session cannot run a second detector without losing its
lines.

## What Changes

- **Comparison.** `compare` runs several detectors on the prepared image of a
  session and gives each one's lines, time, parameters and, with ground truth,
  its scores by end points and by length. The session stays as it is.
- **Fork.** `Session.fork` opens a further session on the same prepared image.
- **Parameter search.** `search_parameters` searches a detector's parameters
  against the ground truth of the session or of several images, with
  `le_algorithm.ParamOptimizer`, reporting progress and ending on request.
- **Search spaces.** The ranges the preset optimizer searches move into
  `resources/presets/lsd_search_spaces.json`, which both read and the
  `lsfm-analyzer` wheel holds.

Non-goals:

- Requests, the web server, the widget and the page. This change is the Python
  side alone.
- Drawing the edge segments behind the lines, or graphs of connected lines.
- A search on several processes.
- Changing a preset. The optimizer searches the same ranges as before.

## Capabilities

### New Capabilities
- `analyzer-comparison`: several detectors run on one image, with their lines,
  times and scores
- `analyzer-parameter-search`: a detector's parameters searched against ground
  truth

### Modified Capabilities
- none

## Impact

- `python/lsfm_analyzer/`: new `comparison.py` and `parameter_search.py`,
  `session.py` (`fork`), `__init__.py`, `BUILD.bazel`, tests, `README.md`
- `resources/`: `presets/lsd_search_spaces.json`, `BUILD.bazel`
- `evaluation/python/`: `tools/optimize_presets.py` reads the file,
  `BUILD.bazel`, a test, `README.md`
- No new dependency and no C++ change. Everything new is MIT and reaches no
  contrib code.
- Documents made stale: `python/lsfm_analyzer/README.md`,
  `evaluation/python/README.md`
- Lister terms: `lsfm_analyzer`, `optimize_presets`, `ParamOptimizer`,
  `CoverageMeasure`

## Interfaces

What each task builds, by its number in `tasks.md`.

- 1.1: `Session.fork(detector=None)`.
- 1.2: `coverage(lines, truth, max_distance=2.0, max_angle=10.0)` gives
  `Coverage`; `compare(session, candidates=None, repeats=1, threshold=5.0,
  max_distance, max_angle, progress, cancelled)` gives `ComparisonEntry` values;
  `Candidate(detector, preset=None, values={})`.
- 2.1: `lsd_search_spaces.json`, per detector a list of
  `[name, type, min, max, step]`.
- 2.2: `search_space(detector)`, `Range(low, high, step=None)`,
  `search_parameters(session, space=None, detector, images, strategy, samples,
  seed, metric, measure, threshold, progress, cancelled)` gives `SearchOutcome`
  with `trials`, `best`, `apply(session)`.

## Decisions

- A comparison and a search run in forks of the session, so the lines, the
  steps and the values of the user stay until `apply` is called.
- The search is the library's `ParamOptimizer`; the analyzer adds no search of
  its own.
- A candidate starts with the values the session holds for its detector, so the
  comparison shows what the user has set.
- The scores of a search are those of `evaluate` (`endpoints`) unless
  `coverage` is chosen, which needs ground truth that marks every line.
- The default search spaces are one data file, read by the preset optimizer too,
  not a second copy in the package.
- `LsdED`, `LsdES` and `LsdHough` get no default space: the preset optimizer
  searches none for them.
- The session's own values are scored first, so the result says whether the
  search found something better.
- A search runs on one thread. Cancel is asked before each detection, so it
  takes at most one detection to end.
- A configuration the detector refuses is counted and left out instead of
  ending the search.
- Profile balanced: Python on an established session and library search.
