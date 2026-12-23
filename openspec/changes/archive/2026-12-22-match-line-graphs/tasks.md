# Tasks

## 1. WP-001 Score junctions on photos and rendered scenes

Depends: none
Touches: `python/lsfm/synthetic/`, `evaluation/python/`, `libs/lsd/README.md`, `docs/internal/backlog.md`

- [x] 1.1 Annotated segments give the junctions they imply
  - Test: `python/lsfm/synthetic/tests/test_evaluation.py::TestAnnotatedJunctions` -- fails today because no such function exists
  - Change: `python/lsfm/synthetic/evaluation.py`, `python/lsfm/synthetic/__init__.py`, `python/lsfm/synthetic/tests/test_evaluation.py`
  - Validate: `bazel test //python/lsfm/synthetic:test_evaluation`
  - Outcome: `bazel test //python/lsfm/synthetic:test_evaluation` passed. The new tests failed first, because `annotated_junctions` could not be imported.
- [x] 1.2 One command scores the graph's junctions on Wireframe, York Urban and rendered scenes, beside chance
  - Test: none -- a command over downloaded photos that never enter the repository; what it computes is tested by 1.1 and by `evaluate_junctions`' own tests
  - Change: `evaluation/python/tools/junction_benchmark.py`, `evaluation/python/BUILD.bazel`, `evaluation/python/README.md`, `evaluation/python/reports/line_graph_report.md`, `libs/lsd/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel run //evaluation/python:junction_benchmark`
  - Outcome: `bazel run //evaluation/python:junction_benchmark -- --jobs 3` scored 462 Wireframe images, 102 York Urban images and 24 rendered views; at 3 px, precision and recall are 14.0/48.5 %, 8.1/55.2 % and 5.8/91.1 %. The rendered precision is low because the scene's textures draw corners that are not listed.

## 2. WP-002 Describe a segment by the segments around it

Depends: none
Touches: `libs/lfd/include/lfd/LineGraphDescriptor.hpp`, `libs/lfd/tests/`, `libs/lfd/README.md`

- [x] 2.1 The descriptor stays the same when the image is turned and moved, and tells equal-looking segments apart
  - Test: `libs/lfd/tests/test_line_graph_matcher.cpp::LineGraphDescriptor.IgnoresRotationAndTranslation` -- fails today because no such descriptor exists
  - Change: `libs/lfd/include/lfd/LineGraphDescriptor.hpp`, `libs/lfd/tests/test_line_graph_matcher.cpp`, `libs/lfd/README.md`
  - Validate: `bazel test //libs/lfd:test_line_graph_matcher`
  - Outcome: `bazel test //libs/lfd:test_line_graph_matcher` passed with 12 tests (2026-12-22); it failed to build without the header. The rows also agreed with the prototype's to 5e-7 on 600 synthetic segments given the same end points; exactly on a bin border, rounding of the end points can decide the bin.

## 3. WP-003 Match the segments and junctions of two graphs

Depends: WP-002
Touches: `libs/lfd/include/lfd/LineGraphMatcher.hpp`, `libs/lfd/tests/`, `libs/lfd/README.md`, `libs/lfd/python/`

- [x] 3.1 Segments with equal appearance are matched by their neighbors
  - Test: `libs/lfd/tests/test_line_graph_matcher.cpp::LineGraphMatcher.TellsEqualLookingSegmentsApart` -- fails today because no such matcher exists
  - Change: `libs/lfd/include/lfd/LineGraphMatcher.hpp`, `libs/lfd/tests/test_line_graph_matcher.cpp`, `libs/lfd/README.md`
  - Validate: `bazel test //libs/lfd:test_line_graph_matcher`
  - Outcome: `bazel test //libs/lfd:test_line_graph_matcher` passed with 27 tests (2026-12-22). With the same distances and pruning, the line matches of the binding and of the prototype agreed on three image pairs, the distances to 2e-6.
- [x] 3.2 Junctions are matched where at least two of their segments are
  - Test: `libs/lfd/tests/test_line_graph_matcher.cpp::LineGraphMatcher.MatchesJunctionsOfMatchedSegments` -- fails today because no such matcher exists
  - Change: `libs/lfd/include/lfd/LineGraphMatcher.hpp`, `libs/lfd/tests/test_line_graph_matcher.cpp`
  - Validate: `bazel test //libs/lfd:test_line_graph_matcher`
  - Outcome: `bazel test //libs/lfd:test_line_graph_matcher` passed, `MatchesJunctionsOfMatchedSegments` included (2026-12-22).
- [x] 3.3 Python describes and matches graphs as arrays
  - Test: `libs/lfd/python/tests/test_le_lfd.py::TestLineGraphMatcher` -- fails today because `le_lfd` has no such classes
  - Change: `libs/lfd/python/src/line_graph_matcher_binding.cpp`, `libs/lfd/python/src/line_graph_matcher_binding.hpp`, `libs/lfd/python/src/module_le_lfd.cpp`, `libs/lfd/python/BUILD.bazel`, `libs/lfd/python/README.md`, `libs/lfd/python/tests/test_le_lfd.py`
  - Validate: `bazel test //libs/lfd/python:all`
  - Outcome: `bazel test //libs/lfd/python:all` passed with 63 tests (2026-12-22).

## 4. WP-004 Compare graph matching with LBD alone

Depends: WP-001, WP-003
Touches: `python/lsfm/synthetic/`, `evaluation/python/`, `docs/internal/backlog.md`

- [x] 4.1 Ranked matches are scored against the segments that show the same line
  - Test: `python/lsfm/synthetic/tests/test_evaluation.py::TestEvaluateRankedMatches` -- fails today because no such metric exists
  - Change: `python/lsfm/synthetic/evaluation.py`, `python/lsfm/synthetic/__init__.py`, `python/lsfm/synthetic/tests/test_evaluation.py`
  - Validate: `bazel test //python/lsfm/synthetic:test_evaluation`
  - Outcome: `bazel test //python/lsfm/synthetic:test_evaluation` passed (2026-12-22).
- [x] 4.2 One command compares LBD alone with graph matching on HPatches and rendered views, and the report answers the question
  - Test: none -- a command over downloaded photos that never enter the repository; what it computes is tested by 4.1
  - Change: `evaluation/python/tools/line_graph_benchmark.py`, `evaluation/python/BUILD.bazel`, `evaluation/python/README.md`, `evaluation/python/reports/line_graph_report.md`, `docs/internal/backlog.md`
  - Validate: `bazel run //evaluation/python:line_graph_benchmark`
  - Outcome: `bazel run -c opt //evaluation/python:line_graph_benchmark -- --jobs 4` (2026-12-22): on 50 HPatches pairs the average precision rises from 0.373 with LBD alone to 0.632 with graph matching, and at each of the five levels; on 102 rendered pairs from 0.459 to 0.841. The answer to the question is yes. An unoptimized run took more than 10 minutes, so the tool's usage names `-c opt`, and `LineGraphDescriptor.hpp` and `LineGraphMatcher.hpp` now describe only the segments that are matched, which cut one match of 7170 detected and 905 usable segments from 1.2 s to 0.4 s.
