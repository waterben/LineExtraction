## 2026-12-28 -- openspec-verify -- b05dc3f -- ready to archive

Mode: first.

- Tasks: all ticked. The requirement and its four scenarios are covered by
  `TestParts` in `test_browser.py` and the profile tests of `test_views.py`.
- Checks on this commit: `web-check`, `bazel test //python/lsfm_analyzer:all`
  (11 of 11), `test-browser` (200 passed), `typecheck-py`, ruff,
  `format-check`, `adr-check`, `task-format-check` passed.
- Documents: the package's `README.md` describes the view and its measured
  speed; no other tracked document describes what changed.
- Left to CI: the C++ and repository-wide checks; no C++ changed.

No CRITICAL or WARNING.
