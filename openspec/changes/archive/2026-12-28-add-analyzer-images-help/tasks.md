# Tasks

## 1. WP-001 Examples, scaling, reset, columns and help

Depends: none
Covers: Examples are loaded; Scaling is chosen and parameters are reset; The table states a line's geometry; The page explains its parts

- [x] 1.1 Add the examples, the interpolation and the reset to the session
  - Test: `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/tests/test_wheel.py` -- the new tests fail today because the names do not exist
  - Change: `python/lsfm_analyzer/examples.py`, `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/BUILD.bazel`, `resources/BUILD.bazel`, `resources/synthetic_simple_gt.csv`, `resources/synthetic_challenge_gt.csv`
  - Validate: `bazel test //python/lsfm_analyzer:all`
- [x] 1.2 Add them to the page, with the table columns and the help
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- the new tests fail today because the controls do not exist
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/web/table.ts`, `python/lsfm_analyzer/web/detector.ts`, `python/lsfm_analyzer/web/help.ts`, `python/lsfm_analyzer/static/viewer.js`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
- [x] 1.3 Document them
  - Test: none -- documentation only
  - Change: `python/lsfm_analyzer/README.md`, `resources/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run task-format-check`
