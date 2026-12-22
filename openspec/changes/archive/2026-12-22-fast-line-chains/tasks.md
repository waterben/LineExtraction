# Tasks

## 1. WP-001 A CPU form as fast as `LsdCC`

Depends: none
Touches: `libs/gpu/**`, `evaluation/performance/**`, `docs/adr/**`, `docs/internal/backlog.md`

- [x] 1.1 Link the edge pixels only, in stripes on all threads
  - Test: `libs/gpu/tests/test_line_chains.cpp::LineChains.TheNumberOfThreadsDoesNotChangeTheResult` -- new; it links the same edges on one thread and on OpenCV's default number and compares points and chains. The cases that are there hold the result itself.
  - Change: `libs/gpu/src/line_chains.cpp`, `libs/gpu/src/line_rules.hpp`, `libs/gpu/include/gpu/detail/line_chains.hpp`, `libs/gpu/tests/test_line_chains.cpp`
  - Validate: `bazel test -c opt //libs/gpu:test_line_chains`, `bazel test --config=tsan //libs/gpu:test_line_chains`
  - Outcome: test-after; both commands passed. The `tsan` configuration gives OpenCV one thread, because OpenCV's pool has a race of its own, so the cases also ran with four threads and that race suppressed: nothing else was reported. In a throwaway program 2829399 chains of 708 runs, over the 102 images of York Urban with two settings and 300 random maps, equal those of the code before
- [x] 1.2 Time it beside `LsdCC` and correct what the documents say
  - Test: none -- a measuring program and documentation
  - Change: `evaluation/performance/tools/compare_line_chains.cpp`, `evaluation/performance/BUILD.bazel`, `evaluation/performance/README.md`, `libs/gpu/README.md`, `docs/adr/0100-link-edge-pixels-in-parallel.md`, `docs/internal/backlog.md`
  - Validate: `bazel run -c opt //evaluation/performance:compare_line_chains -- --time 15`, `python3 -m tools.ci.targets run adr-check`
  - Outcome: both commands passed. On oxygen at 5a5be76 the CPU form takes 49.3 ms where `LsdCC` takes 54.9 at 1920x1080 and 206.1 where it takes 228.0 at 3840x2160 (Linux, median of three runs), 39.7 against 52.5 and 152.5 against 217.4 on Windows (the least disturbed of four runs, another job started during each), so the condition on the speed holds. The device equals the CPU form there on both systems, 253 cases passed and 1 skipped in 15 targets
