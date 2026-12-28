## 2026-12-28 -- openspec-verify -- 406e9e1 -- ready to archive

Mode: first.

- Tasks: all ticked. All three requirement names on the groups' `Covers:` lines
  and the notebook requirement are covered, each scenario by a test in
  `test_browser.py` (`TestParts`) or `test_views.py`.
- Checks on this commit: `web-check`, `bazel test //python/lsfm_analyzer:all`
  (11 of 11), `test-browser` (197 passed), `typecheck-py`, ruff, `format-check`,
  `adr-check`, `task-format-check`, `openspec-validate` passed.
- Documents: `docs/development/ci.md`, `docs/LICENSES.md` and the package's
  `README.md` named `viewer.ts` as the only source; corrected with this section.
  ADR 0101 and 0105 record what was decided then and stay.
- Branch review: the full page's code moved into modules without change of
  behavior, but for a surface with no finite best value, which no longer breaks
  the drawing.
- Left to CI: the C++ and repository-wide checks; no C++ changed.

No CRITICAL or WARNING.
