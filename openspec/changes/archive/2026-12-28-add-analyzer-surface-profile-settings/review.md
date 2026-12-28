## 2026-12-28 -- openspec-verify -- ready to archive

Mode: first.

- Tasks: all ticked. Both added requirements are covered by tests in
  `test_browser.py` (`TestSurface`, `TestProfilePlot`), the session, tool and
  protocol parts by `test_session.py`, `test_tools.py` and `test_protocol.py`.
- Checks: `web-check`, `bazel test //python/lsfm_analyzer:all` (11 of 11),
  `test-browser` (214 passed), `typecheck-py`, ruff, `lint-spell`,
  `task-format-check`, `openspec-validate` passed.
- Documents: the package's `README.md` updated; the spec has the two
  requirements.
- Left to CI: the C++ and repository-wide checks; no C++ changed.

No CRITICAL or WARNING.
