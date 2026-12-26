# Tasks

## 1. WP-001 A session detects lines

Depends: none
Covers: A session needs no web framework; An image is loaded and prepared; Every line of a detection arrives in one array
Touches: `python/lsfm_analyzer/**`, `openspec/config.yaml`

- [x] 1.1 A session loads an image and turns it into gray values
  - Test: `python/lsfm_analyzer/tests/test_session.py::TestImage` -- fails today because the package does not exist
  - Change: `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/py.typed`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_session.py`, `openspec/config.yaml`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: red with `.venv/bin/pytest python/lsfm_analyzer/tests/test_session.py` (cannot import `AnalyzerError` from `lsfm_analyzer`, the package did not exist); then `bazel test //python/lsfm_analyzer:all` passed, 17 tests.
- [x] 1.2 A detection returns every line in an array of its own
  - Test: `python/lsfm_analyzer/tests/test_session.py::TestDetect` -- fails today because nothing detects
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/BUILD.bazel`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: red with `.venv/bin/pytest python/lsfm_analyzer/tests/test_session.py` (cannot import `DETECTORS`, nothing detected); then `bazel test //python/lsfm_analyzer:all` passed, 93 tests. The first green run hung: `LsdBurns` and `LsdFBW` never return, and `LsdBurns`, `LsdCC`, `LsdCP` and `LsdFBW` crash the process, on images with a side of 1 pixel. `detect` refuses a side under 3 pixels.
- [x] 1.3 Scale, noise and blur are applied to the loaded image
  - Test: `python/lsfm_analyzer/tests/test_session.py::TestPreprocessing` -- fails today because nothing prepares the image
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/tests/test_session.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: red with `.venv/bin/pytest python/lsfm_analyzer/tests/test_session.py` (cannot import `Preprocessing`, nothing prepared the image); then `bazel test //python/lsfm_analyzer:all` passed, 120 tests; `typecheck-py`, `lint-py`, `format-check-py`, `agents-check`, `lint-spell`, `hollow-tests-check`, `py-test-exit-check` and `task-format-check` passed. `__init__.py` and `BUILD.bazel` changed too, to export `Preprocessing` and to depend on `le_imgproc`, and `.ruff.toml`, where `agents-check` requires every package under `python/` to be listed as first party. The noise cannot be seeded from Python: it differs after a change of scale or noise and stays while only the blur changes.

## 2. WP-002 A session is tuned

Depends: 1.2
Covers: Parameters are described and set; Presets are applied
Touches: `python/lsfm_analyzer/**`

- [x] 2.1 Parameters are listed and set with their types checked
  - Test: `python/lsfm_analyzer/tests/test_session.py::TestParameters` -- fails today because the session lists none
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/tests/test_session.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: red with `.venv/bin/pytest python/lsfm_analyzer/tests/test_session.py -k Parameters` (39 failed, `Session` had no `parameters` and no `set_parameters`); then `bazel test //python/lsfm_analyzer:all` passed, 188 tests. `__init__.py` changed too, to export `Parameter`. Types are checked, ranges are not: `grad_kernel_size`, `es_use_dir` and `edge_pattern_tolerance` are clamped or rounded by the detector, which the list then shows, and `edge_mag_mul` and `edge_mag_th` are kept in single precision. A probe found values of the right type that crash or hang `detect`: `edge_min_pixels` 0 (`LsdBurns`, `LsdCC`), `edge_partitions` 0, a negative `split_error_distance` (`LsdCC`, `LsdEL`), a negative `edge_max_gap` (`LsdEP`, hangs), a huge or infinite `hough_rho` or `hough_theta`, and -2147483648 for `edge_min_pixels` (`LsdFBW`). Review added bounds for the values that crash or hang a detector (decisions D-001). The `angle_th` of `LsdFBW` is set but not read by the library, which the backlog names.
- [x] 2.2 The fast, balanced and accurate presets are applied
  - Test: `python/lsfm_analyzer/tests/test_session.py::TestPresets` -- fails today because the session knows no preset
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_session.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: red with `.venv/bin/pytest python/lsfm_analyzer/tests/test_session.py` (cannot import `PRESETS`, the session knew no preset); then `bazel test //python/lsfm_analyzer:all` passed, 229 tests; `typecheck-py`, `lint-py`, `format-check-py`, `lint-cpp`, `lint-spell`, `hollow-tests-check`, `py-test-exit-check`, `agents-check` and `task-format-check` passed. `__init__.py` changed too, to export `PRESETS`. On `resources/windmill.jpg` the `accurate` preset of `LsdCC`, `LsdCP` and `LsdEP` returns 3 lines each that hold NaN, which the session passes on.

## 3. WP-003 A result is inspected

Depends: 1.3
Covers: Image layers are computed when asked for; The profile of a line is sampled
Touches: `python/lsfm_analyzer/**`, `libs/imgproc/python/**`

- [x] 3.1 An array of any number type is mapped to 8 bit with its range
  - Test: `libs/imgproc/python/tests/test_le_imgproc.py::TestToDisplay` -- fails today because the function does not exist
  - Change: `libs/imgproc/python/src/filter_binding.cpp`, `libs/imgproc/python/tests/test_le_imgproc.py`, `libs/imgproc/python/README.md`
  - Validate: `bazel test //libs/imgproc/python:all`
  - Outcome: red with `.venv/bin/pytest libs/imgproc/python/tests/test_le_imgproc.py -k ToDisplay` (27 failed, `le_imgproc` had no `to_display`); then `bazel test //libs/imgproc/python:all` passed. NaN and infinity stay out of the range: NaN and -inf become 0, +inf 255, and the range is (0, 0) without a finite value. A constant array becomes all 0. `filter_binding.hpp` and `module_le_imgproc.cpp` changed too, to declare and register `bind_display`. `typecheck-py`, `lint-py`, `format-check-py`, `format-check-cpp`, `lint-cpp`, `lint-spell`, `hollow-tests-check`, `py-test-exit-check` and `agents-check` passed, and `clang_tidy --files` on the two changed `.cpp` files had no finding.
- [x] 3.2 Layers are listed, shown and read at a pixel
  - Test: `python/lsfm_analyzer/tests/test_session.py::TestLayers` -- fails today because the session has no layers
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/tests/test_session.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: red with `.venv/bin/pytest python/lsfm_analyzer/tests/test_session.py -k Layers` (cannot import `Layer`, the session had no layers); then `bazel test //python/lsfm_analyzer:all` passed. `__init__.py` changed too, to export `Layer` and `LayerImage`. All seven detectors give every layer as one channel of the prepared image's size; the `pmap` and `spmap` of `LsdBurns` were all 0 after a detection on every probed image, which the session passes on.
- [x] 3.3 The profile across a detected line is sampled
  - Test: `python/lsfm_analyzer/tests/test_session.py::TestProfile` -- fails today because the session samples none
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_session.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: red with `.venv/bin/pytest python/lsfm_analyzer/tests/test_session.py -k Profile` (40 failed, `Session` had no `profile`); then `bazel test //python/lsfm_analyzer:all` passed. `typecheck-py`, `lint-py`, `format-check-py`, `lint-spell` and `hollow-tests-check` passed on the whole work package.

## 4. WP-004 A front end talks to the session

Depends: WP-002, WP-003
Covers: Requests are answered with a header and buffers; One request at a time, and the newest detection wins
Touches: `python/lsfm_analyzer/**`, `docs/**`

- [x] 4.1 Every session operation is reachable as a request with buffers
  - Test: `python/lsfm_analyzer/tests/test_protocol.py::TestRequests` -- fails today because there is no request interface
  - Change: `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_protocol.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: red with `.venv/bin/pytest python/lsfm_analyzer/tests/test_protocol.py` (cannot import `RequestHandler`, there was no request interface); then `bazel test //python/lsfm_analyzer:all` passed. The interface is `RequestHandler(session).handle(header, buffers)`. A `detect` request takes the layers to answer with, so that lines and layers come from one detection.
- [x] 4.2 A waiting detection gives way to a newer one
  - Test: `python/lsfm_analyzer/tests/test_protocol.py::TestSuperseded` -- fails today because requests are not ordered
  - Change: `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/tests/test_protocol.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: red with `.venv/bin/pytest python/lsfm_analyzer/tests/test_protocol.py -k Superseded` on the handler without turn-taking (6 failed, it had no queue). Against the finished handler, switching supersession off failed 3 tests and reversing the order of the queue failed 2. Then `bazel test //python/lsfm_analyzer:all` passed. A waiting detection is superseded also when a parameter change lies between the two: the newer one sees the change, and a read between them gets no lines rather than stale ones, since every change drops the lines. A later red run, a `detect` with a mistyped `layers` replacing a waiting one, was fixed by checking that field on arrival.
- [x] 4.3 The package is documented and its speed is measured
  - Test: none -- documentation and a benchmark that no test can time reliably
  - Change: `python/lsfm_analyzer/benchmark.py`, `python/lsfm_analyzer/README.md`, `python/lsfm_analyzer/BUILD.bazel`, `docs/adr/0100-analyzer-request-interface.md`, `docs/adr/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run adr-check`
  - Outcome: `adr-check` passed. `bazel run --config=release //python/lsfm_analyzer:benchmark` (optimized build, 4 CPUs, 1632 x 1224, layer `mag`, median of 21) first gave request/bare 1.25 for `LsdCC` and 1.23 for `LsdEL`, over the target of 1.20: `to_display` made two copies of the whole array in double. `libs/imgproc/python/src/filter_binding.cpp`, outside this work package, now maps 16 rows at a time; 168 arrays of all seven types, finite and not, came out bit-identical, and `bazel test //libs/imgproc/python:all` passed. After it, the last run: `LsdBurns` 1.05 (107.6 to 113.1 ms), `LsdCC` 1.13 (52.7 to 59.7), `LsdCP` 1.09 (66.1 to 72.4), `LsdEL` 1.13 (73.1 to 82.9), `LsdEP` 1.12 (81.5 to 91.6), `LsdFBW` 1.04 (152.1 to 158.6), `LsdHoughP` 1.04 (504.7 to 523.6); over four runs `LsdCC` ranged from 1.11 to 1.18. The target is met for `mag` only: the `dir` layer of `LsdEL` and `LsdEP` takes about 40 ms to compute and 20 ms to map, which the README and the backlog name. `typecheck-py`, `lint-py`, `format-check-py`, `format-check-cpp`, `lint-cpp`, `lint-spell`, `agents-check`, `task-format-check`, `hollow-tests-check` and `py-test-exit-check` passed, and `clang_tidy --files` on `filter_binding.cpp` had no finding.
