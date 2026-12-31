# Tasks

## 1. WP-001 The surface, the optimizer and the profile are configured

Depends: none
Covers: The quality surface is computed and drawn as chosen; The profile plot is drawn as chosen

- [x] 1.1 Add the settings of the surface and the optimizer
  - Test: `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_tools.py`, `python/lsfm_analyzer/tests/test_protocol.py` -- the new tests fail today because the values do not exist
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/tools.py`, `python/lsfm_analyzer/protocol.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`
- [x] 1.2 Add the controls to the page
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- the new `TestSurface` and `TestProfilePlot` tests fail today because the controls do not exist
  - Change: `python/lsfm_analyzer/web/surface.ts`, `python/lsfm_analyzer/web/profile.ts`, `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/web/parts.ts`, `python/lsfm_analyzer/static/viewer.js`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
- [x] 1.3 Document the settings
  - Test: none -- documentation only
  - Change: `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run task-format-check`
