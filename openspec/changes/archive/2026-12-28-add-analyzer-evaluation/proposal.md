# Proposal

## Why

The Line Analyzer application measures a detection against ground truth: its
Accuracy Measure panel gives the scores, and its Ground Truth Inspector shows
which lines match which truth line and by how much. The web version has
neither, and this is the last thing it lacks before it replaces the
application. The inspector's matching lives in the Qt window, so Python cannot
use it.

## What Changes

- **Matching in the library.** The inspector's error values and its matching
  move into `libs/algorithm`, with the results they give today, and the
  application calls them there. `AccuracyMeasure` also names the pairs it
  matched.
- **Ground truth files.** The library reads the application's two text formats,
  strictly and within bounds, and converts normalized coordinates as the
  inspector does.
- **Session and requests.** A session loads ground truth, gives the scores, the
  matched and unmatched lines and the inspector's matches, and compares any
  truth line with any detected line.
- **Page.** An `Evaluate` tab: load a file, see the truth lines and which lines
  match, the scores, the inspector's tables for one truth line, a pair of lines
  side by side, the comparison of two runs and its export as LaTeX.

Non-goals:

- Editing ground truth. The application's inspector only shows it.
- The bundled examples behind the `Easy` and `Hard` buttons. Their ground truth
  is not in the repository (`resources/datasets/` is ignored);
  `tools/scripts/generate_example_gt.py` writes it, and the page opens the
  files.
- Changing what the inspector matches, beyond its angle test. That test counts
  some nearly equal lines as almost 180 degrees apart, so the moved matching
  compares orientations instead, and the angle between two lines is at most 90
  degrees. The application uses the moved matching.
- `CoverageMeasure`, which neither tool of the application shows. It stays
  available from Python.
- The inspector's image sources, color maps and grid, which the page already
  has as layers and display choices, and its optimizer button, which is the
  tab `Tools`.

Depends on the change `add-analyzer-detectors-display`.

## Capabilities

### New Capabilities
- `analyzer-evaluation`: detected lines measured against ground truth, in the
  library, the session and the front end

### Modified Capabilities
- none

## Impact

- `libs/algorithm/`: a new header `ground_truth_match.hpp`, `ground_truth.hpp`,
  `accuracy_measure.hpp`, their tests and bindings
- `apps/line_analyzer/extensions/ground_truth_inspector/`: calls the library
- `python/lsfm_analyzer/`: `session.py`, `protocol.py`, `widget.py`,
  `benchmark.py`, `web/viewer.ts` and `static/viewer.js`, tests, `README.md`
- No new dependency. The library code is MIT and reaches no contrib code.
- Documents made stale: `libs/algorithm/README.md`,
  `libs/algorithm/python/README.md`, `python/lsfm_analyzer/README.md`,
  `apps/line_analyzer/extensions/ground_truth_inspector/README.md`,
  `docs/internal/backlog.md`. `resources/README.md`, the accuracy extension's
  `README.md` and `apps/line_analyzer/README.md` stay accurate.
- Lister terms: `AccuracyMeasure`, `GroundTruthLoader`, `Ground Truth`,
  `lsfm_analyzer`, `AnalyzerWidget`

## Interfaces

What each task builds, by its number in `tasks.md`.

- 1.1: `algorithm/ground_truth_match.hpp`. `compare_to_truth(truth, line)` gives
  `error`, `angle_diff` (degrees), `length_diff` (truth minus line),
  `dist_start` and `dist_end` (signed distance of the line's ends to the truth
  line). `match_ground_truth(truth, lines, criteria, max_matches)` gives, for
  each truth line in order, every line that passes the set criteria, with
  absolute end distances. `criteria` holds `max_distance` (1.5), `max_angle`
  (4 degrees) and `max_error` (1.0), each of which may be unset.
- 1.2: `AccuracyMeasure::match(detected, ground_truth)` gives the pairs of
  indices `evaluate` counts.
- 1.3: `GroundTruthLoader::parse(text, limits)` gives one entry per image name,
  in the order of first appearance, or throws `std::invalid_argument` with the
  line number. Five fields are `image_name,x1,y1,x2,y2`, with that header or
  none; four fields are `x1,y1,x2,y2` without one, one entry with an empty
  name. Default limits: 32 MiB, 1,000,000 segments, 20,000 per image, 1024
  bytes per line, 255 per name, coordinates within 1e7. `load_csv` stays as it
  is. At most 100,000 images. `NormalizedGroundTruth` holds `image_width` and `image_height` (16384),
  `reduced_scale` (16, above 0) and `offset` (0.5); with the image's rows,
  `x' = width*x/scale - offset/scale` and
  `y' = rows - height*y/scale - offset/scale`.
- 1.4: in `le_algorithm`, on NumPy arrays and without Python's lock: truth as
  `(n, 4)`, lines as the analyzer's `(m, 6)` rows, whose normal gives the angle.
  `parse_ground_truth`, `match_ground_truth` (pairs `(k, 2)` int32, values
  `(k, 5)` float64), `compare_to_truth`, and on `AccuracyMeasure_f64`
  `match_rows`, `evaluate_rows` and `structural_ap_rows`.
- 2.1: `Session.load_ground_truth(data, normalized=None)`, data `bytes` or
  `str`; `Session.ground_truth_images`, `Session.select_ground_truth(name)`,
  `Session.ground_truth` (`(n, 4)` or `None`), `Session.clear_ground_truth()`.
- 2.2: `Session.evaluate(threshold=5.0)`, threshold 0.5 to 50: `precision`,
  `recall`, `f1`, `sap` (at 5, 10 and 15), `true_positives`,
  `false_positives`, `false_negatives`, `truth_count`, and `line_truth` and
  `truth_line`, the partner of each line and truth line or -1.
- 2.3: `Session.match_ground_truth(distance=1.5, angle=4.0, error=1.0)`, `None`
  leaves a check out, at least one stays; distance and error 0 to 500,000,
  angle 0 to 180. `Session.compare_to_truth(truth, line)`. `evaluate` and
  `match_ground_truth` refuse more than 20,000,000 pairs of a truth line and a
  line, and `match_ground_truth` more than 1,000,000 matches.
- 2.4: requests of the same names, plus `ground_truth`, which answers the
  images, the chosen one and its lines. `load_ground_truth` takes the file as
  one buffer. Loading, choosing and clearing count as changes in the widget.
- 3.1 to 3.4: the tab `Evaluate`, after `Tools`.

## Decisions

- The matching lives in `libs/algorithm` beside `AccuracyMeasure` and
  `GroundTruthLoader`, so the application and Python give the same numbers.
- Files are read in C++ from the bytes the client sends; the server opens no
  path a client names. `load_csv`, which the evaluation tools use, is not
  changed, nor are the application's two file loaders.
- Ground truth stays when another image is loaded, as in the application.
  Several images in one file are chosen by name; one is chosen by itself.
- The two tools match differently (one to one by end points, or every line
  within distance, angle and error), so the page says which of the two its
  colors show.
- Lines and truth lines cross as arrays, with no object per line.
- Profile balanced: a contained C++ move with characterization tests, a parser
  for untrusted files, and an established session and front-end design.
