# Tasks

## 1. WP-001 Match the same segments in less time

Depends: none
Touches: `libs/lfd/include/lfd/`, `libs/lfd/tests/`, `libs/lfd/benchmarks/`, `libs/lfd/BUILD.bazel`, `libs/lfd/README.md`, `docs/BAZEL.md`, `README.md`

- [ ] 1.1 The matcher gives the scores its description states, on any number of threads
  - Test: `libs/lfd/tests/test_line_graph_matcher.cpp::LineGraphMatcher.AgreesWithADirectCalculation` -- will pass on arrival, because the result must not change; a window of the angle test that is a tenth too narrow makes it fail
  - Change: `libs/lfd/include/lfd/LineGraphMatcher.hpp`, `libs/lfd/include/lfd/LineGraphDescriptor.hpp`, `libs/lfd/tests/test_line_graph_matcher.cpp`
  - Validate: `bazel test //libs/lfd:test_line_graph_matcher`
- [ ] 1.2 An image is prepared once and matched to several others
  - Test: `libs/lfd/tests/test_line_graph_matcher.cpp::LineGraphMatcher.MatchesPreparedViews` -- fails today because there is no `prepare`
  - Change: `libs/lfd/include/lfd/LineGraphMatcher.hpp`, `libs/lfd/include/lfd/LineGraphDescriptor.hpp`, `libs/lfd/tests/test_line_graph_matcher.cpp`, `libs/lfd/README.md`
  - Validate: `bazel test //libs/lfd:test_line_graph_matcher`
- [ ] 1.3 One command measures a match with and without prepared views
  - Test: none -- a benchmark, whose timing is not a test result
  - Change: `libs/lfd/benchmarks/bench_line_graph.cpp`, `libs/lfd/BUILD.bazel`, `docs/BAZEL.md`, `README.md`
  - Validate: `bazel run -c opt //libs/lfd:bench_line_graph`

## 2. WP-002 Prepared views in Python, and the new times

Depends: WP-001
Touches: `libs/lfd/python/`, `libs/lfd/README.md`, `evaluation/python/reports/line_graph_report.md`

- [ ] 2.1 Python prepares an image once and matches it to several others
  - Test: `libs/lfd/python/tests/test_le_lfd.py::TestLineGraphMatcher::test_matches_prepared_views` -- fails today because `le_lfd` has no `prepare`
  - Change: `libs/lfd/python/src/line_graph_matcher_binding.cpp`, `libs/lfd/python/README.md`, `libs/lfd/python/tests/test_le_lfd.py`, `libs/lfd/README.md`
  - Validate: `bazel test //libs/lfd/python:all`
- [ ] 2.2 The report gives the new time per pair, with the same scores
  - Test: none -- a command over downloaded photos that never enter the repository
  - Change: `evaluation/python/reports/line_graph_report.md`
  - Validate: `bazel run -c opt //evaluation/python:line_graph_benchmark -- --jobs 1`
