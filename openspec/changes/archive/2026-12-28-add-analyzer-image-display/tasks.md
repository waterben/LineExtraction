# Tasks

## 1. WP-001 The image is drawn as chosen

Depends: none
Covers: How the image is drawn is chosen; The view goes to the image or a line

- [x] 1.1 Give the prepared image's colors over the protocol
  - Test: `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py` -- the new tests fail today because there is no `prepared_colors` and no `color_image`
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`
- [x] 1.2 Add the choices to the page
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- the new `TestImageDisplay` tests fail today because the controls do not exist
  - Change: `python/lsfm_analyzer/web/canvas.ts`, `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
- [x] 1.3 Document the choices and note what is left
  - Test: none -- documentation only
  - Change: `python/lsfm_analyzer/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run task-format-check`
