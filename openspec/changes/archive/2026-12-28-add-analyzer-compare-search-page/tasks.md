# Tasks

## 1. WP-001 Long work runs beside the requests

Depends: none
Covers: Long work runs beside the requests; Edge segments are a layer; Connected lines are given as a graph

- [x] 1.1 Run a comparison and a search as jobs a front end can end
  - Test: `python/lsfm_analyzer/tests/test_jobs.py` -- fails today because there is no such operation
  - Change: `python/lsfm_analyzer/jobs.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/comparison.py`, `python/lsfm_analyzer/parameter_search.py`, `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/widget.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_jobs.py`, `python/lsfm_analyzer/tests/test_wheel.py`
  - Validate: `bazel test //python/lsfm_analyzer:test_jobs //python/lsfm_analyzer:test_wheel`
- [x] 1.2 Give the edge segments and the graph of connected lines
  - Test: `python/lsfm_analyzer/tests/test_jobs.py` -- fails today because there is no layer `edge_segments` and no `line_graph`
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/tests/test_jobs.py`, `python/lsfm_analyzer/tests/test_session.py`
  - Validate: `bazel test //python/lsfm_analyzer:test_jobs //python/lsfm_analyzer:test_session`

## 2. WP-002 The page compares, searches and draws the graph

Depends: WP-001
Covers: Detectors are compared in the front end; Parameters are searched from the front end; The line graph can be drawn

- [x] 2.1 Add the tab `Compare` and the line graph switch
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- fails today because the page has no tab `Compare`
  - Change: `python/lsfm_analyzer/web/compare.ts`, `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`
  - Validate: `python3 -m tools.ci.targets run test-browser`
- [x] 2.2 Measure and document what the page now does
  - Test: none -- documents and a benchmark
  - Change: `python/lsfm_analyzer/benchmark.py`, `python/lsfm_analyzer/README.md`, `README.md`, `docs/adr/README.md`
  - Validate: `python3 -m tools.ci.targets run adr-check`
