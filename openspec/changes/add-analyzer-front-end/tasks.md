# Tasks

## 1. WP-001 The server carries the requests

Depends: none
Covers: The web server is closed to others
Touches: `python/lsfm_analyzer/**`, `tools/bazel/python/**`, `pyproject.toml`, `uv.lock`, `docs/LICENSES.md`

- [x] 1.1 A loopback server answers requests over a WebSocket, with token, origin and host checks
  - Test: `python/lsfm_analyzer/tests/test_server.py` -- fails today because there is no server
  - Change: `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/tests/test_server.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/README.md` (how requests travel over the socket), `tools/bazel/python/requirements.in`, `tools/bazel/python/requirements_lock.txt`, `pyproject.toml`, `uv.lock`, `docs/LICENSES.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: red first, `test_server` failed on the missing `lsfm_analyzer.server`; then `bazel test //python/lsfm_analyzer:all` passes 3 of 3 (tornado 6.6.2), and `uv run pytest` (tornado 6.5.4) 1943 passed, 13 skipped. Overlay checks for `docs/LICENSES.md`: `license-check` clean, `core-build` 112 of 112. Also passed `ruff check`, `ruff format --check`, `typecheck-py`, `lint-spell`, `lint-cpp`, `format-check-cpp`, `uv lock --check`. The server is a Bazel target of its own, `//python/lsfm_analyzer:server`, so the core keeps no web framework. `MODULE.bazel.lock` changed with the pip requirements, and `bindings-lock` added hashes to every entry of `requirements_lock.txt`; no version there changed besides the added `tornado`. The review changed: the command opens a mode-0600 redirect file in a private temporary directory, so no command line holds the token; `wait()` and `stop()` wait on an event, so an interrupted command ends after the request that runs, tested with a real SIGINT; `http://[::1]:PORT` is no origin of its own; `--allow-origin` refuses `*` and an empty port; the close code 1001 is asserted and documented as best effort; the port-in-use test requires exit code 2. After these, `bazel test //python/lsfm_analyzer:all` passes 3 of 3, `test_server` 20 runs in a row, `uv run pytest python/lsfm_analyzer` 518 passed, and `ruff`, `typecheck-py` and `lint-spell` are clean

## 2. WP-002 A person detects, tunes and inspects in a browser

Depends: 1.1
Covers: An image and its lines are shown; A result is tuned in the front end; A result is inspected; The shipped script is the compiled source
Touches: `python/lsfm_analyzer/**`, `tools/typescript/**`, `.agents/project.toml`, `.github/**`, `pyproject.toml`, `uv.lock`, `docs/**`, `.gitignore`

- [x] 2.1 The front end loads an image, detects and draws the lines, and its compiled file is checked
  - Test: `python/lsfm_analyzer/tests/test_browser.py::TestShow` -- fails today because there is no page
  - Change: `python/lsfm_analyzer/web/`, `python/lsfm_analyzer/static/`, `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/tests/test_browser.py`, `tools/typescript/`, `.agents/project.toml`, `.github/ci.toml`, `pyproject.toml`, `uv.lock`, `docs/LICENSES.md`, `docs/development/ci.md`
  - Validate: `python3 -m tools.ci.targets run web-check test-browser`
  - Outcome: red first, the five tests of `test_browser.py` failed with no `static/` and no page; then `web-check` and `test-browser` pass, 5 tests (TypeScript 6.0.3, Playwright 1.63.0). `server.py` needed no change. `TestCompiled` runs the mapped `web-check` against an edited copy of `static/`. Also changed beyond the `Change:` line: `.github/ci-scopes.toml`, `.github/pr_labeler_config.yml`, `tools/dev/check-requirements.txt`, `docs/development/ci-scopes.md` and `local-setup.md`. Also passed `lint-py`, `lint-shell`, `lint-yaml`, `lint-spell`, `lint-actions`, `format-check-py`, `typecheck-py`, `agents-check`, `project-check`, `skill-refs-check`, the other contract checks, `uv run pytest tools` (1230 passed, 8 skipped), and for `docs/LICENSES.md` `license-check` and `core-build`. The review changed: a wheel turn during a drag stays; the zoom test's wait can fail; `test-browser` installs Chromium only where it cannot be launched (`INSTALL_FLAGS=` leaves the system packages out), so it ran here without installing; `tools/dev/check-requirements.txt` names `node` for it

- [x] 2.2 Detector, parameters, presets and preprocessing are tuned, one detection at a time
  - Test: `python/lsfm_analyzer/tests/test_browser.py::TestTune` -- fails today because the page has no controls
  - Change: `python/lsfm_analyzer/web/`, `python/lsfm_analyzer/static/`, `python/lsfm_analyzer/tests/test_browser.py`
  - Validate: `python3 -m tools.ci.targets run web-check test-browser`
  - Outcome: red first, the five `TestTune` tests timed out on the missing controls; then `web-check` and `test-browser` pass, 10 tests; `ruff`, `typecheck-py` and `lint-spell` clean. The collected changes are checked on both sides: the frames the page sends and the values the server's session sees per detection. The review changed: a control typed into and put back shows the value in use again; a running detection reads as busy and the button says so; a failed detection says that it failed, not "0 lines"; its error goes with the next detection that succeeds; the parameter and preset controls wait for a new detector; a connection closed for size is explained; every expected count differs from the one before

- [x] 2.3 Layers, pixel values, line picking, the line table and the profile
  - Test: `python/lsfm_analyzer/tests/test_browser.py::TestInspect` -- fails today because the page shows lines only
  - Change: `python/lsfm_analyzer/web/`, `python/lsfm_analyzer/static/`, `python/lsfm_analyzer/tests/test_browser.py`
  - Validate: `python3 -m tools.ci.targets run web-check test-browser`
  - Outcome: red first, the five `TestInspect` tests failed on the missing layers, table and profile; then `web-check` and `test-browser` pass, 15 tests in about 10 s. `bazel test //python/lsfm_analyzer:all` passes; a plain `uv run pytest python/lsfm_analyzer` skips the browser file. The profile samples what is shown, the image or the layer. With release bindings, `resources/windmill.jpg` (300 x 448, 834 lines), headless Chromium with software WebGL, median of 11 from the Detect click to the finished drawing: 44 ms at device scale 1 and 62 ms at 2, about 34 ms of it until the draw is submitted; a bare `Session.detect` takes 20 to 28 ms. The Qt application was not measured. The package README describes the page. The review changed: a picture being fetched counts as busy and the canvas names what it shows (`data-shown`), which the layer tests wait for; tests added for a setting changed while a layer is shown and for a failed detection; a failed profile request leaves no old profile. After it, `web-check` and `test-browser` pass, 25 tests, five runs in a row

## 3. WP-003 Notebooks and other pages embed it

Depends: 2.3
Covers: Another page can embed the front end; A notebook shows the analyzer; A saved notebook shows a picture
Touches: `python/lsfm_analyzer/**`, `examples/**`, `tools/bazel/python/**`, `pyproject.toml`, `uv.lock`, `docs/LICENSES.md`

- [x] 3.1 A widget runs the front end against a session in the kernel and keeps a still picture
  - Test: `python/lsfm_analyzer/tests/test_widget.py` and `python/lsfm_analyzer/tests/test_browser.py::TestWidget` -- fail today because there is no widget
  - Change: `python/lsfm_analyzer/widget.py`, `python/lsfm_analyzer/web/`, `python/lsfm_analyzer/static/`, `python/lsfm_analyzer/tests/`, `python/lsfm_analyzer/BUILD.bazel`, `tools/bazel/python/requirements.in`, `tools/bazel/python/requirements_lock.txt`, `pyproject.toml`, `uv.lock`, `docs/LICENSES.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`, then `python3 -m tools.ci.targets run web-check test-browser`
  - Outcome: red first, `test_widget` failed on the missing `lsfm_analyzer.widget` and the `TestWidget` tests failed against the script without a `render`; then `bazel test //python/lsfm_analyzer:all` passes 4 of 4 (anywidget 0.11.0; the uv environment has 0.9.21), and `web-check` and `test-browser` pass, 39 tests in all. A widget given an image detects it at once, so `lines` and the still picture are there without a view; `selected` is -1 again once the lines are others. Checked in JupyterLab with the example notebook, which found two faults the fake notebook did not, each fixed test-first: Enter in a field raised no `change` in an output, so the controls commit on Enter themselves; an upload over Jupyter's 10 MiB message limit dropped the kernel's connection and left the view busy, so the view refuses it. Another found on reading the diff, red first: a `selected` set right after `refresh()` was overwritten by the reload. Also changed beyond the `Change:` line: `MODULE.bazel.lock` with the pip requirements, and the package README. Overlay checks for `docs/LICENSES.md`: `license-check` clean, `core-build` 113 of 113. After the review, red first: a request that changes the session is told to every view, and the other views read it anew without detecting; a selection made among lines that a detection then replaces is dropped, while one set in Python after `refresh()` stays; a removed view's lost WebGL context is asserted, which failed with `loseContext` taken out; the README, the notebook and `docs/JUPYTER.md` say when the still picture shows and list the notebook; the line table's columns have a gap at notebook width. Then `web-check`, `test-browser` (45 tests) and `bazel test //python/lsfm_analyzer:all` (4 of 4) pass, and two real views in JupyterLab stayed in step
- [x] 3.2 The element works in a page from an allowed origin and sends events
  - Test: `python/lsfm_analyzer/tests/test_browser.py::TestEmbed` -- fails today because no other page can load the script
  - Change: `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/web/`, `python/lsfm_analyzer/static/`, `python/lsfm_analyzer/tests/`
  - Validate: `python3 -m tools.ci.targets run web-check test-browser`
  - Outcome: red first, the three `TestEmbed` tests of the element failed against the script without it; `test_a_page_of_another_origin_gets_nothing` passed on arrival, since the server's CORS headers were there, and failed once the server was made to allow every origin, then restored. `web-check` and `test-browser` pass. `server.py` needed no change. Chromium 159: a page on `127.0.0.1` or `localhost` needs no permission; a page taken as of a public address space (`--ip-address-space-overrides`) has script and socket blocked until `local-network-access` is granted, which the package README says. After the review, red first: `url` is a property that reflects the attribute, also when set before the element is defined; a changed `url` is asserted to give the old WebGL context back
- [x] 3.3 An example notebook shows the widget, the element and the server
  - Test: none -- the notebook run is its check
  - Change: `examples/notebooks/demo_web_line_analyzer.ipynb`, `examples/README.md`
  - Validate: `uv run python -m tools.notebooks.execute examples/notebooks/demo_web_line_analyzer.ipynb`
  - Outcome: `uv run python -m tools.notebooks.execute examples/notebooks/demo_web_line_analyzer.ipynb` ok, and `format-check-notebooks` clean; run in JupyterLab too, where the view detects, selects and reloads. Also passed `lint-py`, `format-check-py`, `typecheck-py`, `lint-spell`, `lint-cpp`, `format-check-cpp`, `agents-check`, `project-check`, `uv lock --check`, and `uv run pytest` 1971 passed, 14 skipped. After the review the notebook's text says where its still picture shows, `docs/JUPYTER.md` lists it, and it runs as before

## 4. WP-004 It ships and is documented

Depends: WP-003
Covers: The analyzer installs as a wheel
Touches: `python/**`, `tools/license_check.py`, `tools/release/**`, `docs/**`, `README.md`

- [ ] 4.1 The `lsfm-analyzer` wheel installs beside `lsfm` and holds the presets and the page
  - Test: `python/lsfm_analyzer/tests/test_session.py::TestPresets` -- fails today when the preset file lies inside the package only
  - Change: `python/BUILD.bazel`, `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/tests/test_session.py`, `tools/license_check.py`, `docs/LICENSES.md`, `docs/BAZEL.md`
  - Validate: `python3 -m tools.ci.targets run license-check`, then `bazel build //python:lsfm_wheel //python:lsfm_analyzer_wheel` installed into an empty environment
- [ ] 4.2 The package is documented and the click-to-drawn time is measured
  - Test: none -- documentation
  - Change: `python/lsfm_analyzer/README.md`, `docs/adr/0101-analyzer-front-end.md`, `docs/adr/README.md`, `docs/internal/backlog.md`, `README.md`
  - Validate: `python3 -m tools.ci.targets run adr-check`
