# Tasks

## 1. WP-001 A session can be shared and writes its files

Depends: none
Covers: A session reports its changes; A session is used from several threads; Results are written by the session

- [x] 1.1 Report changes and lock the session
  - Test: `python/lsfm_analyzer/tests/test_session.py` -- new tests fail today because the session has no `subscribe` and no `lock`
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:test_session`
  - Outcome: `Session.lock`, `.revision`, `.subscribe` and `Change`; every other public member takes the lock and the outermost call reports once. `bazel test //python/lsfm_analyzer:all` passes (7/7).
- [x] 1.2 Write CSV and LaTeX in Python and answer them as requests
  - Test: `python/lsfm_analyzer/tests/test_export.py` -- fails today because there is no `export` module
  - Change: `python/lsfm_analyzer/export.py`, `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/BUILD.bazel`, `python/lsfm_analyzer/tests/test_export.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: new `export.py`, `Session.csv` and `Session.latex`, `Matches.lines`, requests `csv` and `latex`. The LaTeX and numbers matched the page's earlier writer byte for byte in a one-off comparison of 400 random inputs. `test_wheel.py` changed too, to expect `export.py` in the wheel.

## 2. WP-002 The front ends follow the session

Depends: WP-001
Covers: The web app follows a script's session when asked to; A page that follows does not change the session; A script waits while its session is looked at; A notebook shows the analyzer

- [x] 2.1 Serve a script's session and wait with it
  - Test: `python/lsfm_analyzer/tests/test_server.py` -- new tests fail today because the server takes no session and has no `show`
  - Change: `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/tests/test_server.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:test_server`
  - Outcome: `BackgroundServer(session=...)` and `server.show`; each connection keeps a request handler of its own and hears of the others' changes. `test_server` passes.
- [x] 2.2 Let notebook views follow by themselves
  - Test: `python/lsfm_analyzer/tests/test_widget.py` -- new tests fail today because a change from Python sends the views nothing
  - Change: `python/lsfm_analyzer/widget.py`, `python/lsfm_analyzer/tests/test_widget.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:test_widget`
  - Outcome: a widget subscribes to its session and unsubscribes on `close`; `refresh` is no longer needed. `test_widget` passes; its failure and refresh tests changed with the behavior.
- [x] 2.3 Let the page follow, and save what the session writes
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page does not follow a script and writes its files itself
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: the page follows notices, one read at a time, and saves the CSV and LaTeX the session writes. `web-check` passes, `test-browser` passes (188, the JupyterLab test included). `examples/notebooks/demo_web_line_analyzer.ipynb` changed too, to show the live view; it runs.

## 3. WP-003 JupyterLab is tested, and the records say what holds

Depends: WP-002
Covers: A notebook shows the analyzer

- [x] 3.1 Test the widget in a running JupyterLab
  - Test: `python/lsfm_analyzer/tests/test_jupyterlab.py` -- fails today because no test starts JupyterLab; it passes on arrival with 2.2 and 2.3, and without the widget's follow its change from Python never shows
  - Change: `python/lsfm_analyzer/tests/test_jupyterlab.py`, `.agents/project.toml`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run test-browser`
  - Outcome: `test_jupyterlab.py` runs a notebook in a JupyterLab it starts. With the widget's subscription replaced by a no-op it failed (status stayed at 8 lines, 12 expected).
- [x] 3.2 Record the decision and drop the planned removal of the Qt application
  - Test: none -- documentation only
  - Change: `docs/adr/0104-analyzer-live-view.md`, `docs/adr/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run adr-check`
  - Outcome: ADR 0104, ADR 0100 marked as extended by it, the backlog entry removed. `docs/development/ci.md` names the JupyterLab test. `adr-check` passes.
