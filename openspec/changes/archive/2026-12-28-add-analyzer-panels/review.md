## 2026-12-28 -- openspec-verify -- the panels on the merged base -- ready to archive

Mode: first.

- Tasks: all ticked. Both requirements and their scenarios are covered by
  `TestPanels` in `test_browser.py` and `test_views.py`.
- Checks on this tree: `web-check`, `bazel test //python/lsfm_analyzer:all`
  (11 of 11), `test-browser` (225 passed), `typecheck-py`, `lint`, ruff,
  `format-check`, `format-check-notebooks`, the new notebook run,
  `license-check`, `adr-check`, `task-format-check`, `proposals-check`,
  `project-check`, `docs-pages-check` passed.
- Documents: the package's `README.md` describes the parts and their measured
  speed; `docs/adr/0107-analyzer-views.md` and the views spec are updated; the
  examples are listed in `examples/README.md`.
- Left to CI: the C++ and repository-wide checks; no C++ changed.

No CRITICAL or WARNING.
