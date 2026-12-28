# Tasks

## 1. WP-001 The library matches, counts and reads ground truth

Depends: none
Covers: Lines are matched with ground truth as the inspector matches them; Detected lines are scored against ground truth; Ground truth files are read strictly and within bounds; Evaluation travels as arrays and keeps pace with the application

- [x] 1.1 Move the inspector's matching into the library with unchanged results
  - Test: `libs/algorithm/tests/test_ground_truth_match.cpp` -- fails today because there is no `ground_truth_match.hpp`; its expected values are worked out from the inspector's code, except the angle, which compares orientations, so that opposite directions match, and each check is left out once
  - Change: `libs/algorithm/include/algorithm/ground_truth_match.hpp`, `libs/algorithm/tests/test_ground_truth_match.cpp`, `apps/line_analyzer/extensions/ground_truth_inspector/ground_truth_inspector.cpp`, `apps/line_analyzer/extensions/ground_truth_inspector/ground_truth_inspector.h`, `apps/line_analyzer/extensions/ground_truth_inspector/README.md`, `libs/algorithm/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/algorithm:all`, `bazel build --config=release //libs/algorithm:all`, `bazel build //apps/line_analyzer:app_line_analyzer`, `python3 -m tools.ci.targets run doc-check-cpp`
  - Outcome: `ground_truth_match.hpp` holds the matching and the application calls it. The values are the inspector's but for the angle, which compares orientations. The error value of an exact perpendicular crossing stays not a number. The application now also builds with `--config=release`, so that backlog entry is gone.
- [x] 1.2 Name the pairs the accuracy measure counts
  - Test: `libs/algorithm/tests/test_algorithm.cpp` -- new tests fail today because `AccuracyMeasure` has no `match`; the existing score tests stay as they are
  - Change: `libs/algorithm/include/algorithm/accuracy_measure.hpp`, `libs/algorithm/tests/test_algorithm.cpp`, `libs/algorithm/README.md`
  - Validate: `bazel test //libs/algorithm:all`, `python3 -m tools.ci.targets run doc-check-cpp`
  - Outcome: `match` returns (detected, truth) index pairs, nearest first, and `evaluate` counts them; the earlier score tests pass unchanged. The pair list is no longer reserved for every combination.
- [x] 1.3 Read ground truth text strictly and within bounds
  - Test: `libs/algorithm/tests/test_ground_truth_parse.cpp` -- fails today because there is no `parse`; every refusal and every bound of the requirement has a case
  - Change: `libs/algorithm/include/algorithm/ground_truth.hpp`, `libs/algorithm/tests/test_ground_truth_parse.cpp`, `apps/line_analyzer/extensions/ground_truth_inspector/ground_truth_inspector.cpp`, `libs/algorithm/README.md`
  - Validate: `bazel test //libs/algorithm:all`, `bazel test --config=asan //libs/algorithm:all`, `bazel build //apps/line_analyzer:app_line_analyzer`, `python3 -m tools.ci.targets run doc-check-cpp`
  - Outcome: `GroundTruthLoader::parse` reads strictly within `GroundTruthLimits`, with a second overload for normalized coordinates and the image's rows; `NormalizedGroundTruth::to_image` is the one conversion, which the inspector calls. Empty lines and a byte order mark are skipped; white space around numbers is refused.
- [x] 1.4 Offer reading, matching and scoring on arrays in Python
  - Test: `libs/algorithm/python/tests/test_le_algorithm.py` -- new tests fail today because the functions do not exist; the array scores equal those of `evaluate` on segments
  - Change: `libs/algorithm/python/src/algorithm_binding.cpp`, `libs/algorithm/python/tests/test_le_algorithm.py`, `libs/algorithm/python/README.md`
  - Validate: `bazel test //libs/algorithm/python:all`, `python3 -m tools.ci.targets run license-check`, `python3 -m tools.ci.targets run core-build`
  - Outcome: `parse_ground_truth`, `NormalizedGroundTruth`, `match_ground_truth`, `compare_to_truth`, and `match_rows`, `evaluate_rows` and `structural_ap_rows` on the double measure, which also has the name `AccuracyMeasure_f64`.

## 2. WP-002 The session evaluates against ground truth

Depends: WP-001
Covers: A session holds ground truth for its image; Detected lines are scored against ground truth; Ground truth files are read strictly and within bounds; Evaluation travels as arrays and keeps pace with the application

- [x] 2.1 Load, choose and clear ground truth in a session
  - Test: `python/lsfm_analyzer/tests/test_session.py` -- new tests fail today because the session has no ground truth
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:test_session`
  - Outcome: The session has `load_ground_truth`, `ground_truth_images`, `ground_truth_image`, `select_ground_truth`, `ground_truth` and `clear_ground_truth`. A file without a line is refused. Normalized options are a mapping or the library's `NormalizedGroundTruth`; normalized coordinates use the prepared image's rows at load time.
- [x] 2.2 Score the lines and name each one's partner
  - Test: `python/lsfm_analyzer/tests/test_session.py` -- new tests fail today because the session has no `evaluate`
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:test_session`
  - Outcome: `evaluate` gives an `Evaluation`; `sap` is the one mean F1 at 5, 10 and 15 pixels, as the application shows. A detection that found no line is scored; no detection is refused.
- [x] 2.3 Give the inspector's matches and compare a chosen pair
  - Test: `python/lsfm_analyzer/tests/test_session.py` -- new tests fail today because the session has no `match_ground_truth`; the bounds on pairs and matches have cases
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:test_session`
  - Outcome: `match_ground_truth` gives `Matches` (`pairs` and `values` arrays) and `compare_to_truth` five values by row numbers, the distances signed. Both bounds are checked with cases at the real limits.
- [x] 2.4 Answer the evaluation requests and keep widget views in step
  - Test: `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/tests/test_widget.py` -- new tests fail today because the operations do not exist; wrong types, missing buffers and a path in place of a file are refused
  - Change: `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/widget.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/tests/test_widget.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: The operations `load_ground_truth`, `ground_truth`, `select_ground_truth`, `clear_ground_truth`, `evaluate`, `match_ground_truth` and `compare_to_truth` answer with arrays. A widget marks a ground truth change as one that leaves the other views' selection.
- [x] 2.5 Time evaluation and matching against the bare library calls
  - Test: none -- the benchmark reports times and judges none
  - Change: `python/lsfm_analyzer/benchmark.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel run --config=release //python/lsfm_analyzer:benchmark`
  - Outcome: For 10,000 lines against 1,000 truth lines on four cores, `evaluate` takes 313 ms against 319 ms bare (0.98) and `match_ground_truth` 24.1 ms against 23.8 ms (1.01). The benchmark's Bazel target now depends on `le_algorithm`, in `BUILD.bazel`.

## 3. WP-003 The page evaluates and inspects

Depends: WP-002
Covers: The front end shows ground truth and the scores; A ground truth line is inspected; Two runs are compared

- [x] 3.1 Load ground truth on the page and draw its lines
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because there is no tab `Evaluate`; a name with markup stays text
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: The tab `Evaluate` loads, chooses and clears ground truth and draws the chosen lines over the image while it is open. It reads the session's ground truth only while open, again after another host may have changed it. A file over 32 MiB is refused unsent.
- [x] 3.2 Show the scores and color matched and unmatched lines
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page shows no scores
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: **Evaluate** shows the scores and colors lines and truth lines by the accuracy measure's pairs, with a legend. Other lines or ground truth clear them; a late answer is dropped and a refused request is not repeated. A valid threshold after a refused one evaluates again.
- [x] 3.3 Inspect one truth line and a chosen pair
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page lists no truth lines
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: **Match** lists the inspector's matches per truth line, chosen in a list or the image, highlights them, alone on request, and compares any truth line with any selected line. The lists have elements only for the rows in view. Nothing edits ground truth. A check ticked again after a refusal matches again.

- [x] 3.4 Compare two runs and save them as LaTeX
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page keeps no earlier matches
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: While comparing, the matches from before a change stand beside those after it, with the change of each error in percent where the counts agree, and save as the inspector's LaTeX tables, the image name escaped. The new matches wait for the tab to be open. The backlog entry is gone. The changes in percent are worked out once per two sets, not per row in view.
