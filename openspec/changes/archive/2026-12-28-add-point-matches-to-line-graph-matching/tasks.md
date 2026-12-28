# Tasks

## 1. WP-001 The matcher takes matched points

Depends: none
Covers: Matched points support segment pairs; Matched points add candidates; Matching without points is unchanged; Points are accepted from Python

- [x] 1.1 Let matched points support segment pairs and add candidates, in C++ and Python
  - Test: `libs/lfd/tests/test_line_graph_matcher.cpp`, `libs/lfd/python/tests/test_le_lfd.py` -- fail today because `match` takes no points
  - Change: `libs/lfd/include/lfd/LineGraphMatcher.hpp`, `libs/lfd/python/src/line_graph_matcher_binding.cpp`, `libs/lfd/python/tests/test_le_lfd.py`, `libs/lfd/tests/test_line_graph_matcher.cpp`, `libs/lfd/benchmarks/bench_line_graph.cpp`, `libs/lfd/README.md`, `libs/lfd/python/README.md`, `openspec/config.yaml`
  - Validate: `bazel test //libs/lfd/...`
  - Outcome: `match` and `match_views` take points; four options; without points the matches of the benchmark are the ones from before. A review found that the header no longer compiled for `cv::Point_` segments, that the documented distance left out the points and that no test showed a far point adding nothing; all three are fixed. `bazel test //libs/lfd/...` passed, and `clang-format` and `clang-tidy` on the changed files. `bench_line_graph` with 750 segments and 1000 points: 47 ms against 31 ms on four threads

## 2. WP-002 The benchmark measures the gain

Depends: WP-001
Covers: The benchmark scores matching with points

- [x] 2.1 Score matching with points from files and record the results
  - Test: `evaluation/python/tests/test_line_graph_points.py` -- fails today because the benchmark reads no points
  - Change: `evaluation/python/tools/line_graph_benchmark.py`, `evaluation/python/tests/test_line_graph_points.py`, `evaluation/python/BUILD.bazel`, `evaluation/python/reports/line_graph_report.md`, `evaluation/python/README.md`
  - Validate: `bazel test //evaluation/python:test_line_graph_points`
  - Outcome: `--write-photos` and `--points`; the report has the section "Points from a point matcher": AP 0.627 to 0.738 on HPatches and 0.480 to 0.630 on ETH3D with LoMa-B points. A review found a variant row that changed the neighbor count instead of the point count (now 0.580), untested scoring with points and a wrong `--points` folder passing in silence; all are fixed. `bazel test //evaluation/python:test_line_graph_points` passed
