# Tasks

## 1. WP-001 Lines are changed in steps

Depends: none
Covers: A line is changed; Changes are steps that can be undone; The session writes its script; The profile of a line is sampled; A notebook shows the analyzer

- [x] 1.1 Move and set a line of a session, and undo each step
  - Test: `python/lsfm_analyzer/tests/test_session.py` -- new tests fail today because `Session` has no `move_line`, `set_line`, `moved_line`, `undo` or `steps`
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/__init__.py`
  - Validate: `bazel test //python/lsfm_analyzer:test_session`
  - Outcome: `bazel test //python/lsfm_analyzer:test_session` failed with 60 new tests before the change and passes after it. The test oracle `direct_profile` now builds its segment from the row's normal, as the profile does; with `from_endpoints` four layer profiles differed by about 1e-12
- [x] 1.2 Write the script that repeats a session
  - Test: `python/lsfm_analyzer/tests/test_session.py` -- a new test runs the script and compares the lines; fails today because there is no `script`
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/tests/test_session.py`
  - Validate: `bazel test //python/lsfm_analyzer:test_session`
  - Outcome: `bazel test //python/lsfm_analyzer:test_session` failed with 14 tests while `script` was taken out (it was first written with the step records of 1.1) and passes with it
- [x] 1.3 Ask for changes, undo, steps and script over requests, and keep the notebook's selection through an edit
  - Test: `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/tests/test_widget.py` -- new tests fail today because the operations are unknown
  - Change: `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/widget.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/tests/test_widget.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:test_protocol //python/lsfm_analyzer:test_widget`
  - Outcome: `bazel test //python/lsfm_analyzer:test_protocol //python/lsfm_analyzer:test_widget` failed with 18 and 5 tests before the change and passes after it. `bazel test //python/lsfm_analyzer:all` (5 targets) passes, and so do `python3 -m tools.ci.targets run lint-py`, `format-check-py` and `typecheck-py`

## 2. WP-002 Tools plug into a session

Depends: WP-001
Covers: A tool is a Python class; Tools are listed and added; The web server finds installed tools

- [x] 2.1 Run a tool on a session's lines as one step, with flip normals and flip direction built in
  - Test: `python/lsfm_analyzer/tests/test_tools.py` -- fails today because `lsfm_analyzer.tools` does not exist
  - Change: `python/lsfm_analyzer/tools.py`, `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_tools.py`, `python/lsfm_analyzer/tests/test_wheel.py`, `python/BUILD.bazel`
  - Validate: `bazel test //python/lsfm_analyzer:test_tools //python/lsfm_analyzer:test_session //python/lsfm_analyzer:test_wheel`
  - Outcome: `bazel test //python/lsfm_analyzer:test_tools` failed to build before the change, `lsfm_analyzer/tools.py` missing. `bazel test //python/lsfm_analyzer:test_tools //python/lsfm_analyzer:test_session //python/lsfm_analyzer:test_wheel` passes after it, as do `python3 -m tools.ci.targets run lint-py`, `format-check-py` and `typecheck-py`. `python/BUILD.bazel` needed no change, the wheel takes the library's sources; `tests/test_wheel.py` names the new module
- [x] 2.2 List and run tools over requests, and let the web server add installed ones
  - Test: `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/tests/test_server.py` -- new tests fail today because the operations and the entry points are unknown
  - Change: `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/tests/test_server.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:test_protocol //python/lsfm_analyzer:test_server`
  - Outcome: `bazel test //python/lsfm_analyzer:test_protocol //python/lsfm_analyzer:test_server //python/lsfm_analyzer:test_widget` failed with 10, 2 and 1 tests before the change and passes after it. The widget keeps its selection through a `run_tool` request too, in `widget.py` with its test. `bazel test //python/lsfm_analyzer:all` (6 targets) passes, and so do `python3 -m tools.ci.targets run lint-py`, `format-check-py` and `typecheck-py`; the README's tool example runs
- [x] 2.3 Record why a tool returns data and never draws
  - Test: none -- a document
  - Change: `docs/adr/0102-analyzer-tools.md`, `docs/adr/README.md`
  - Validate: `python3 -m tools.ci.targets run adr-check`
  - Outcome: `python3 -m tools.ci.targets run adr-check` passes with the record and its row in the index

## 3. WP-003 The page edits lines and runs tools

Depends: WP-002
Covers: A selected line is edited; Steps are undone and results saved; A tool is run from the front end

- [x] 3.1 Edit the selected line by sliders, numbers and dragging, with Keep and Reset, and keep the session's lines on a refresh
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page has no Lines tab
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/static/index.html`, `python/lsfm_analyzer/tests/test_browser.py`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: `python3 -m tools.ci.targets run test-browser` failed with 20 new tests before the change (45 passed) and passes after it (65 tests); `python3 -m tools.ci.targets run web-check` passes, and so do `bazel test //python/lsfm_analyzer:all` (6 targets), `lint-py`, `format-check-py` and `typecheck-py`. A view of a widget now learns from the `changed` message whether the change was an edit, so `widget.py` and one assertion of `tests/test_widget.py` changed too; the views also keep the session's lines when they are first shown. After a review, a pending move is dropped when another view changes its line; a new test failed before the fix and `test-browser` (81 tests) and `web-check` pass with it
- [x] 3.2 List and undo steps, flip, save CSV, show the script and run added tools on the page
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page has no steps and no Tools tab
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/static/index.html`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: `python3 -m tools.ci.targets run test-browser` failed with 12 new tests before the change (65 passed) and passes after it (78 tests, one of them added for a drag that ends when the selection changes); `python3 -m tools.ci.targets run web-check` passes, and so do `bazel test //python/lsfm_analyzer:all` (6 targets), `lint`, `format-check-py` and `typecheck-py`. The tab `Tools` shows every added tool, whatever tab it names, so that none is out of reach. After a review, the move controls, drag, Keep, the flips, Undo and Run wait while a tool or an undo is unanswered; two new tests failed before the fix and pass with it, in the 81 of `test-browser`, with `web-check` passing
- [x] 3.3 Bring the backlog up to the five steps of the web Line Analyzer
  - Test: none -- a document
  - Change: `docs/internal/backlog.md`
  - Validate: none -- prose, no link changes
  - Outcome: the backlog's items on line tools, remaining detectors, detector profiles, evaluation and the 3D plot are now the four steps that remain and the end of the Qt application; `python3 -m tools.ci.targets run lint` passes
