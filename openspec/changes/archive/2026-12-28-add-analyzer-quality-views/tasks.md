# Tasks

## 1. WP-001 The libraries sample quality, arrows and points

Depends: none
Covers: The quality of a line is sampled over shift and rotation; Gradient arrows are computed from the image; A line is sampled at points; Surfaces, arrows and samples travel as arrays

- [x] 1.1 Give the precision optimizer the quality surface of a line, in the library and in Python
  - Test: `libs/algorithm/tests/test_precision_surface.cpp`, `libs/algorithm/python/tests/test_le_algorithm.py` -- fail today because there is no surface
  - Change: `libs/algorithm/include/algorithm/precision_optimize.hpp`, `libs/algorithm/tests/test_precision_surface.cpp`, `libs/algorithm/python/src/algorithm_binding.cpp`, `libs/algorithm/python/tests/test_le_algorithm.py`, `libs/algorithm/README.md`, `libs/algorithm/python/README.md`
  - Validate: `bazel test //libs/algorithm/...`, `python3 -m tools.ci.targets run doc-check-cpp`
  - Outcome: `PrecisionOptimize::surface` returns a `Surface` (values, value, best shift, rotation and value) and throws `std::invalid_argument` below 2 samples or for another magnitude type; Python answers it as a tuple, a `ValueError`. Red seen (no member `surface`), then `bazel test //libs/algorithm/...` 9/9 (also `--config=release` for the two new suites) and `doc-check-cpp` pass.
- [x] 1.2 Compute gradient arrows in the image library and in Python
  - Test: `libs/imgproc/tests/test_gradient_arrows.cpp`, `libs/imgproc/python/tests/test_le_imgproc.py` -- fail today because there are no arrows
  - Change: `libs/imgproc/include/imgproc/gradient_arrows.hpp`, `libs/imgproc/tests/test_gradient_arrows.cpp`, `libs/imgproc/python/src/filter_binding.cpp`, `libs/imgproc/python/tests/test_le_imgproc.py`, `libs/imgproc/README.md`, `libs/imgproc/python/README.md`
  - Validate: `bazel test //libs/imgproc/...`, `python3 -m tools.ci.targets run doc-check-cpp`
  - Outcome: new `imgproc/gradient_arrows.hpp` and `le_imgproc.gradient_arrows`; `process` of the three derivative gradients releases the lock. `filter_binding.hpp` and `module_le_imgproc.cpp` changed too, beyond the planned paths, to declare and register the binding. Red seen (missing header; 11 Python failures), then `bazel test //libs/imgproc/...` and `doc-check-cpp` pass.
- [x] 1.3 Sample a line at points and with a chosen interpolation in `le_geometry`
  - Test: `libs/geometry/python/tests/test_le_geometry.py` -- new tests fail today because there is no `line_samples` and `line_profile` takes no interpolation
  - Change: `libs/geometry/python/src/geometry_binding.cpp`, `libs/geometry/python/tests/test_le_geometry.py`, `libs/geometry/python/README.md`
  - Validate: `bazel test //libs/geometry/python:all`
  - Outcome: `line_samples` and `line_samples_f64`, and `interpolation` on `line_profile`; a position is measured from `start_point()` toward `end_point()`, a segment without a direction is all NaN. Red seen (new tests failed), then `bazel test //libs/geometry/python:all` passes; `format-check-cpp`, `lint-cpp` and clang-tidy on the touched translation units are clean, `typecheck-py` passes.

## 2. WP-002 The session answers them

Depends: WP-001
Covers: The quality of a line is sampled over shift and rotation; Gradient arrows are computed from the image; A line is sampled at points; Surfaces, arrows and samples travel as arrays

- [x] 2.1 Answer the quality surface of a line
  - Test: `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py` -- fail today because there is no surface
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: `Session.quality_surface` returns a `QualitySurface`; op `surface` answers the four values in the header and the grid as array `values`. The session keeps the `SobelGradient` object and drops it where the prepared image is replaced. Red seen (29 new tests failed), then `bazel test //python/lsfm_analyzer:all` 6/6, `typecheck-py`, `lint-py` pass.
- [x] 2.2 Answer gradient arrows, and time the surface and the arrows
  - Test: `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py` -- fail today because there are no arrows
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/benchmark.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`, `bazel run --config=release //python/lsfm_analyzer:benchmark`
  - Outcome: `Session.gradient_arrows` and op `arrows`; a cell that cuts the image into more than ten million blocks is refused (D-006). Red seen (25 new tests failed), then `bazel test //python/lsfm_analyzer:all` 6/6. Benchmark, release, 2 MP, four cores, first / median with the gradient kept: `arrows` 87.6 / 83.7 ms (13,228,960 bytes), `surface` 41 samples 6.5 / 0.8 ms, 101 samples 9.0 / 3.7 ms, on the longest line, 186 px.
- [x] 2.3 Answer the points of a line and a profile with a chosen sampling
  - Test: `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py` -- fail today because neither exists
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: `Session.line_samples` and op `line_samples`; `profile` takes `step` and `interpolation`, bounded as D-006 says. Red seen (43 new tests failed), then `bazel test //python/lsfm_analyzer:all` 6/6.

## 3. WP-003 The page shows them

Depends: WP-002
Covers: Gradient arrows are drawn over the image; The full profile of a selected line is shown; The quality surface of a selected line is shown

- [x] 3.1 Draw gradient arrows over the image on request
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page has no arrows
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: an `arrows` switch beside `shown` with cell, threshold and scaled; the arrows are one instanced `LINES` draw in WebGL, under the lines, asked for one request at a time and dropped where the image or a value has changed. Red seen (no `arrows` control), then `web-check` and `test-browser` pass (96).
    After review: the arrows are asked for again where another view takes a preprocessing back while a layer is shown, and the page starts with blocks of 8 (D-007). Tests seen failing first; `test-browser` passes (116).

- [x] 3.2 Show the full profile of the selected line
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page draws the mean alone, at fixed offsets
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: a `full` switch, off at first, adds the values, the cross-section, the along plot, the position slider and the value there, and marks the position in the image; only then are line samples asked for, the cross-section one request at a time. A number outside its range is set to the nearest one inside (range from 1, sample distance from 0.1). Red seen (no `full` control), then `web-check` and `test-browser` pass (104).
    After review: while the position slider is dragged, each answer shows, then the latest place is asked for. Test seen failing first; `test-browser` passes (116).

- [x] 3.3 Show the quality surface of the selected line, rotatable
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page has no surface
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: the figure switches between `Profile` and `Surface`; the surface is painted back to front on a 2D canvas with mesh lines, axes, both marks and their text, is turned by dragging without a request, and is asked for one request at a time, only while shown. The backlog's entry is removed. Red seen (no `show-surface`), then `web-check` and `test-browser` pass (111), as do `lint`, `format-check-py`, `typecheck-py`, `hollow-tests-check`, `bazel test //python/lsfm_analyzer:all`, `openspec validate --strict` and `task-format-check` (after giving decision D-006 a work package as its scope).
    After review: a failed request is not sent again, and a surface of the line as it was is taken away; before, a refused move repeated the request without end. Tests seen failing first; `web-check`, `test-browser` (116), `lint`, `format-check-py` and `hollow-tests-check` pass.
