# Tasks

## 1. WP-001 Build and validate the graph

Depends: none
Touches: `libs/lsd/include/lsd/`, `libs/lsd/tests/`, `libs/lsd/README.md`, `examples/lsd/`

- [x] 1.1 A fitted line reports an offset and angle variance that match its measured error
  - Test: `libs/lsd/tests/test_line_graph.cpp::LineUncertainty.MatchesMonteCarloScatter` -- fails today because no line reports a variance
  - Change: `libs/lsd/include/lsd/line_uncertainty.hpp`, `libs/lsd/tests/test_line_graph.cpp`
  - Validate: `bazel test //libs/lsd:test_line_graph`
  - Outcome: passed; the predicted variance is within 12 % of the scatter of 4000 fits
- [x] 1.2 Segments that meet share a typed node with a position and a covariance
  - Test: `libs/lsd/tests/test_line_graph.cpp::LineGraph.TypesEveryJunction` -- fails today because no graph exists
  - Change: `libs/lsd/include/lsd/line_graph.hpp`, `libs/lsd/tests/test_line_graph.cpp`
  - Validate: `bazel test //libs/lsd:test_line_graph`
  - Outcome: passed; also `TellsBendsAndCornersOfAChain` and `KeepsSeparateLinesApart`. A bend below the least angle became a type of its own, never exported
- [x] 1.3 A junction without gradient evidence along each branch is dissolved
  - Test: `libs/lsd/tests/test_line_graph.cpp::LineGraph.RejectsAMeetingWithoutEdges` -- fails today because no graph exists
  - Change: `libs/lsd/include/lsd/line_graph.hpp`, `libs/lsd/tests/test_line_graph.cpp`
  - Validate: `bazel test //libs/lsd:test_line_graph`
  - Outcome: passed; the default threshold is 2.5 instead of 0, because neighboring gradients share pixels: at noise 5 precision rose from about 92 to 97 % for 1 to 2 % of recall
- [x] 1.4 Known corners of rendered scenes are found at the stated precision and recall
  - Test: `libs/lsd/tests/test_line_graph.cpp::LineGraph.FindsRenderedCorners` -- fails today because no graph exists
  - Change: `libs/lsd/include/lsd/line_graph.hpp`, `libs/lsd/tests/test_line_graph.cpp`, `libs/lsd/README.md`, `examples/lsd/src/lsd_graph.cpp`, `examples/lsd/README.md`
  - Validate: `bazel test //libs/lsd:test_line_graph`, `bazel build //examples/lsd:lsd_graph`
  - Outcome: passed on three other seeds with 48 scenes each: precision 96 to 98 %, recall 92 to 97 % of junctions 10 px apart and 80 to 86 % of all, normalized error 2.2 to 2.5

## 2. WP-002 Export junctions and bind the graph

Depends: WP-001
Touches: `libs/lsd/include/lsd/line_graph.hpp`, `libs/lsd/tests/`, `libs/lsd/README.md`, `libs/lsd/python/`, `python/lsfm/synthetic/`, `docs/internal/backlog.md`

- [x] 2.1 Validated junctions export as flat point-on-line constraints
  - Test: `libs/lsd/tests/test_line_graph.cpp::LineGraph.ExportsPointOnLineConstraints` -- fails today because the graph has no export
  - Change: `libs/lsd/include/lsd/line_graph.hpp`, `libs/lsd/tests/test_line_graph.cpp`, `libs/lsd/README.md`
  - Validate: `bazel test //libs/lsd:test_line_graph`
  - Outcome: passed; the test came with the graph, whose header and test file it shares
- [x] 2.2 Python builds the graph from a detector and reads it as arrays
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestLineGraph` -- fails today because `le_lsd` has no graph
  - Change: `libs/lsd/python/src/line_graph_binding.cpp`, `libs/lsd/python/src/line_graph_binding.hpp`, `libs/lsd/python/src/module_le_lsd.cpp`, `libs/lsd/python/BUILD.bazel`, `libs/lsd/python/README.md`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`
  - Outcome: passed for float and double; other detectors go through their base class, without support points
- [x] 2.3 Detected junctions are scored against known ones
  - Test: `python/lsfm/synthetic/tests/test_evaluation.py::TestEvaluateJunctions` -- fails today because no such metric exists
  - Change: `python/lsfm/synthetic/evaluation.py`, `python/lsfm/synthetic/__init__.py`, `python/lsfm/synthetic/tests/test_evaluation.py`, `docs/internal/backlog.md`
  - Validate: `bazel test //python/lsfm/synthetic:test_evaluation`
  - Outcome: passed; the backlog also lists defects found in the support ranges of `LsdCC` and `LsdCP`
