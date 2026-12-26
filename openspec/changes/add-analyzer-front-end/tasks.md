# Tasks

## 1. WP-001 The server carries the requests

Depends: none
Covers: The web server is closed to others
Touches: `python/lsfm_analyzer/**`, `tools/bazel/python/**`, `pyproject.toml`, `uv.lock`, `docs/LICENSES.md`

- [ ] 1.1 A loopback server answers requests over a WebSocket, with token, origin and host checks
  - Test: `python/lsfm_analyzer/tests/test_server.py` -- fails today because there is no server
  - Change: `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/tests/test_server.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/README.md` (how requests travel over the socket), `tools/bazel/python/requirements.in`, `tools/bazel/python/requirements_lock.txt`, `pyproject.toml`, `uv.lock`, `docs/LICENSES.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`

## 2. WP-002 A person detects, tunes and inspects in a browser

Depends: 1.1
Covers: An image and its lines are shown; A result is tuned in the front end; A result is inspected; The shipped script is the compiled source
Touches: `python/lsfm_analyzer/**`, `tools/typescript/**`, `.agents/project.toml`, `.github/**`, `pyproject.toml`, `uv.lock`, `docs/**`, `.gitignore`

- [ ] 2.1 The front end loads an image, detects and draws the lines, and its compiled file is checked
  - Test: `python/lsfm_analyzer/tests/test_browser.py::TestShow` -- fails today because there is no page
  - Change: `python/lsfm_analyzer/web/`, `python/lsfm_analyzer/static/`, `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/tests/test_browser.py`, `tools/typescript/`, `.agents/project.toml`, `.github/ci.toml`, `pyproject.toml`, `uv.lock`, `docs/LICENSES.md`, `docs/development/ci.md`
  - Validate: `python3 -m tools.ci.targets run web-check test-browser`
- [ ] 2.2 Detector, parameters, presets and preprocessing are tuned, one detection at a time
  - Test: `python/lsfm_analyzer/tests/test_browser.py::TestTune` -- fails today because the page has no controls
  - Change: `python/lsfm_analyzer/web/`, `python/lsfm_analyzer/static/`, `python/lsfm_analyzer/tests/test_browser.py`
  - Validate: `python3 -m tools.ci.targets run web-check test-browser`
- [ ] 2.3 Layers, pixel values, line picking, the line table and the profile
  - Test: `python/lsfm_analyzer/tests/test_browser.py::TestInspect` -- fails today because the page shows lines only
  - Change: `python/lsfm_analyzer/web/`, `python/lsfm_analyzer/static/`, `python/lsfm_analyzer/tests/test_browser.py`
  - Validate: `python3 -m tools.ci.targets run web-check test-browser`

## 3. WP-003 Notebooks and other pages embed it

Depends: 2.3
Covers: Another page can embed the front end; A notebook shows the analyzer; A saved notebook shows a picture
Touches: `python/lsfm_analyzer/**`, `examples/**`, `tools/bazel/python/**`, `pyproject.toml`, `uv.lock`, `docs/LICENSES.md`

- [ ] 3.1 A widget runs the front end against a session in the kernel and keeps a still picture
  - Test: `python/lsfm_analyzer/tests/test_widget.py` and `python/lsfm_analyzer/tests/test_browser.py::TestWidget` -- fail today because there is no widget
  - Change: `python/lsfm_analyzer/widget.py`, `python/lsfm_analyzer/web/`, `python/lsfm_analyzer/static/`, `python/lsfm_analyzer/tests/`, `python/lsfm_analyzer/BUILD.bazel`, `tools/bazel/python/requirements.in`, `tools/bazel/python/requirements_lock.txt`, `pyproject.toml`, `uv.lock`, `docs/LICENSES.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`, then `python3 -m tools.ci.targets run web-check test-browser`
- [ ] 3.2 The element works in a page from an allowed origin and sends events
  - Test: `python/lsfm_analyzer/tests/test_browser.py::TestEmbed` -- fails today because no other page can load the script
  - Change: `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/web/`, `python/lsfm_analyzer/static/`, `python/lsfm_analyzer/tests/`
  - Validate: `python3 -m tools.ci.targets run web-check test-browser`
- [ ] 3.3 An example notebook shows the widget, the element and the server
  - Test: none -- the notebook run is its check
  - Change: `examples/notebooks/demo_web_line_analyzer.ipynb`, `examples/README.md`
  - Validate: `uv run python -m tools.notebooks.execute examples/notebooks/demo_web_line_analyzer.ipynb`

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
