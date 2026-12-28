# Tasks

## 1. WP-001 Tools show results

Depends: none
Covers: A tool is a Python class; A tool shows results of fixed kinds; A session keeps results of the current lines; A tool can follow the selection; Requests carry the results; A session reports its changes; The web server finds installed tools

- [x] 1.1 Add the result kinds, keep them in the session, carry them in requests and load installed tools in the widget
  - Test: `python/lsfm_analyzer/tests/test_tool_results.py`, `python/lsfm_analyzer/tests/test_widget.py` -- fail today because there is no result kind and the widget loads no installed tool
  - Change: `python/lsfm_analyzer/results.py`, `python/lsfm_analyzer/installed.py`, `python/lsfm_analyzer/tools.py`, `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/widget.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_tool_results.py`, `python/lsfm_analyzer/tests/test_widget.py`, `python/lsfm_analyzer/tests/test_server.py`, `python/lsfm_analyzer/tests/test_wheel.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/README.md`, `docs/adr/0105-analyzer-tool-results.md`, `docs/adr/0102-analyzer-tools.md`, `docs/adr/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: as planned. `run_tool` returns a tuple, `Session.tool_results` keeps it, and a following tool's results are returned only. `test_protocol.py` changed too, for the listed `follows`.
