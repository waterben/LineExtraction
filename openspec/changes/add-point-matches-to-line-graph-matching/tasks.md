# Tasks

## 1. WP-001 The matcher takes matched points

Depends: none
Covers: Matched points support segment pairs; Matched points add candidates; Matching without points is unchanged; Points are accepted from Python

- [ ] 1.1 Let matched points support segment pairs and add candidates, in C++ and Python
  - Test: `libs/lfd/tests/test_line_graph_matcher.cpp`, `libs/lfd/python/tests/test_le_lfd.py` -- fail today because `match` takes no points
  - Change: `libs/lfd/include/lfd/LineGraphMatcher.hpp`, `libs/lfd/python/src/line_graph_matcher_binding.cpp`, `libs/lfd/python/tests/test_le_lfd.py`, `libs/lfd/tests/test_line_graph_matcher.cpp`, `libs/lfd/benchmarks/bench_line_graph.cpp`, `libs/lfd/README.md`, `libs/lfd/python/README.md`, `openspec/config.yaml`
  - Validate: `bazel test //libs/lfd/...`

## 2. WP-002 The benchmark measures the gain

Depends: WP-001
Covers: The benchmark scores matching with points

- [ ] 2.1 Score matching with points from files and record the results
  - Test: `evaluation/python/tests/test_line_graph_points.py` -- fails today because the benchmark reads no points
  - Change: `evaluation/python/tools/line_graph_benchmark.py`, `evaluation/python/tests/test_line_graph_points.py`, `evaluation/python/BUILD.bazel`, `evaluation/python/reports/line_graph_report.md`, `evaluation/python/README.md`
  - Validate: `bazel test //evaluation/python:test_line_graph_points`
