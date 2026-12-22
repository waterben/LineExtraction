# Tasks

## 1. WP-001 Match the same segments in less time

Depends: none
Touches: `libs/lfd/include/lfd/`, `libs/lfd/tests/`, `libs/lfd/benchmarks/`, `libs/lfd/python/`, `libs/lfd/BUILD.bazel`, `libs/lfd/README.md`, `docs/BAZEL.md`, `README.md`, `evaluation/python/reports/line_graph_report.md`

- [x] 1.1 The matcher gives the scores its description states, on any number of threads
  - Test: `libs/lfd/tests/test_line_graph_matcher.cpp::LineGraphMatcher.AgreesWithADirectCalculation` -- will pass on arrival, because the result must not change; a window of the angle test that is a tenth too narrow makes it fail
  - Change: `libs/lfd/include/lfd/LineGraphMatcher.hpp`, `libs/lfd/include/lfd/LineGraphDescriptor.hpp`, `libs/lfd/tests/test_line_graph_matcher.cpp`
  - Validate: `bazel test //libs/lfd:test_line_graph_matcher`
  - Outcome: `bazel test //libs/lfd:test_line_graph_matcher` passed with 33 tests (2026-12-22). The result was right before too, so the test passed on arrival; with the window of the angle test a tenth too narrow it failed, with distances off by 2e-5. On the 50 HPatches pairs of the benchmark, all 20,244 line matches, their distances and all junction matches are bit for bit those of the previous version, with one thread and with four.
- [x] 1.2 An image is prepared once and matched to several others
  - Test: `libs/lfd/tests/test_line_graph_matcher.cpp::LineGraphMatcher.MatchesPreparedViews` -- fails today because there is no `prepare`
  - Change: `libs/lfd/include/lfd/LineGraphMatcher.hpp`, `libs/lfd/include/lfd/LineGraphDescriptor.hpp`, `libs/lfd/tests/test_line_graph_matcher.cpp`, `libs/lfd/README.md`
  - Validate: `bazel test //libs/lfd:test_line_graph_matcher`
  - Outcome: `bazel test //libs/lfd:test_line_graph_matcher` passed, `MatchesPreparedViews` and `RejectsViewsThatDoNotFit` included (2026-12-22). They need `prepare`, which did not exist.
- [x] 1.3 One command measures a match with and without prepared views
  - Test: none -- a benchmark, whose timing is not a test result
  - Change: `libs/lfd/benchmarks/bench_line_graph.cpp`, `libs/lfd/BUILD.bazel`, `docs/BAZEL.md`, `README.md`
  - Validate: `bazel run -c opt //libs/lfd:bench_line_graph`
  - Outcome: `bazel run -c opt //libs/lfd:bench_line_graph` (2026-12-22, 750 segments, one thread and four): 80 and 29 ms per match, 77 and 22 ms with prepared views. Per HPatches pair, the mean falls from 272 to 137 ms on one thread and from 255 to 42 ms on four; with prepared views it is 113 and 32 ms. The answer to the question: the matches are the same, and on one thread the time is halved within the accuracy of the measurement (1.99 times as fast), but not beyond doubt. Prepared views (2.4 times) and four threads (6 times) clear the mark.
- [x] 1.4 Python prepares an image once and matches it to several others
  - Test: `libs/lfd/python/tests/test_le_lfd.py::TestLineGraphMatcher::test_matches_prepared_views` -- fails today because `le_lfd` has no `prepare`
  - Change: `libs/lfd/python/src/line_graph_matcher_binding.cpp`, `libs/lfd/python/README.md`, `libs/lfd/python/tests/test_le_lfd.py`, `libs/lfd/README.md`
  - Validate: `bazel test //libs/lfd/python:all`
  - Outcome: `bazel test //libs/lfd/python:all` passed with 65 tests (2026-12-22); the new ones need `prepare` and `match_views`, which did not exist.
- [x] 1.5 The report gives the new time per pair, with the same scores
  - Test: none -- a command over downloaded photos that never enter the repository
  - Change: `evaluation/python/reports/line_graph_report.md`
  - Validate: `bazel run -c opt //evaluation/python:line_graph_benchmark -- --jobs 1`
  - Outcome: `bazel run -c opt //evaluation/python:line_graph_benchmark -- --jobs 1` (2026-12-22) with the old and the new matcher: every score of the HPatches and rendered tables is the same, and the time per HPatches pair falls from 246 to 62 ms. Both differ slightly from the published tables, LBD alone included, because the library changed elsewhere since; the report says so. ETH3D was not run, as its photos take 10 GB; the matcher's result is unchanged.
