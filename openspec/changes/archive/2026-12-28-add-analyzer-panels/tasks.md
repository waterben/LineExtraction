# Tasks

## 1. WP-001 Panels on their own

Depends: none
Covers: A panel changes the session, A part is used in an application of one's own

- [x] 1.1 Move the page's table, detector, tool and evaluation code into modules
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- the existing tests of the page
  - Change: `python/lsfm_analyzer/web/table.ts`, `python/lsfm_analyzer/web/detector.ts`, `python/lsfm_analyzer/web/tools.ts`, `python/lsfm_analyzer/web/evaluation.ts`, `python/lsfm_analyzer/web/controls.ts`, `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
- [x] 1.2 Add the panels, their elements and notebook classes
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- `TestPanels`; `python/lsfm_analyzer/tests/test_views.py` -- `TestPanels`
  - Change: `python/lsfm_analyzer/web/panels.ts`, `python/lsfm_analyzer/web/link.ts`, `python/lsfm_analyzer/web/parts.ts`, `python/lsfm_analyzer/web/elements.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/views.py`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/tests/test_views.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`, `python3 -m tools.ci.targets run test-browser`
- [x] 1.3 Add the example web app and notebook, and document the parts
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- the example web app of `TestPanels`
  - Change: `examples/web_app/app.py`, `examples/web_app/page.html`, `examples/web_app/BUILD.bazel`, `examples/web_app/README.md`, `examples/notebooks/demo_web_line_analyzer_parts.ipynb`, `examples/README.md`, `python/lsfm_analyzer/README.md`, `docs/adr/0107-analyzer-views.md`
  - Validate: `python3 -m tools.ci.targets run task-format-check`, `python3 -m tools.ci.targets run adr-check`
