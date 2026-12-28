# Tasks

## 1. WP-001 The page shows tool results

Depends: none
Covers: What a tool shows is drawn; A following tool runs by itself

- [x] 1.1 Draw the results, follow the selection and document both
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- fails today because the page draws no result and runs no tool by itself
  - Change: `python/lsfm_analyzer/web/results.ts`, `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run test-browser`
  - Outcome: as planned. The drawing of long paths and of many marks was made faster after measuring.
