# Tasks

## 1. WP-001 The profile as a view of its own

Depends: none
Covers: A view shows the profile of a line

- [x] 1.1 Move the profile into its own module and add the element
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- the new profile tests of `TestParts`
  - Change: `python/lsfm_analyzer/web/profile.ts`, `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/web/parts.ts`, `python/lsfm_analyzer/web/elements.ts`, `python/lsfm_analyzer/web/link.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
- [x] 1.2 Add `ProfileView` and document the view
  - Test: `python/lsfm_analyzer/tests/test_views.py` -- the profile tests
  - Change: `python/lsfm_analyzer/views.py`, `python/lsfm_analyzer/README.md`, `python/lsfm_analyzer/tests/test_views.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`, `python3 -m tools.ci.targets run task-format-check`
