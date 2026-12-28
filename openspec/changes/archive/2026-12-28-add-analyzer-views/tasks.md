# Tasks

## 1. WP-001 The page's code is split and the views are built on it

Depends: none
Covers: Views of one session share it; A view takes numbers without a session; A lost graphics context is made again

- [x] 1.1 Split the page's source into modules and give the surface a view of its own
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- the existing tests hold the page to what it did before
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/web/transport.ts`, `python/lsfm_analyzer/web/canvas.ts`, `python/lsfm_analyzer/web/geometry.ts`, `python/lsfm_analyzer/web/latest.ts`, `python/lsfm_analyzer/web/controls.ts`, `python/lsfm_analyzer/web/surface.ts`, `python/lsfm_analyzer/static/viewer.js`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
- [x] 1.2 Add the session link and the elements
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- the new `TestParts` tests fail today because the elements do not exist
  - Change: `python/lsfm_analyzer/web/link.ts`, `python/lsfm_analyzer/web/parts.ts`, `python/lsfm_analyzer/web/elements.ts`, `python/lsfm_analyzer/web/canvas.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`

## 2. WP-002 The views in a notebook, and the records

Depends: WP-001
Covers: A notebook shows single views

- [x] 2.1 Add `LineView` and `SurfaceView`
  - Test: `python/lsfm_analyzer/tests/test_views.py` -- fails today because there is no `views` module
  - Change: `python/lsfm_analyzer/views.py`, `python/lsfm_analyzer/widget.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_views.py`, `python/lsfm_analyzer/tests/test_wheel.py`, `python/lsfm_analyzer/tests/test_jupyterlab.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`, `python3 -m tools.ci.targets run test-browser`
- [x] 2.2 Document the views and record the decision
  - Test: none -- documentation only
  - Change: `python/lsfm_analyzer/README.md`, `docs/adr/0107-analyzer-views.md`, `docs/adr/README.md`
  - Validate: `python3 -m tools.ci.targets run adr-check`, `python3 -m tools.ci.targets run task-format-check`
