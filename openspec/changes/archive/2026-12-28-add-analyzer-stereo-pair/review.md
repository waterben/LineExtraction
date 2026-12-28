# Review

## 2026-12-28 -- author's own pass -- no fresh-context review

Found and fixed while testing, each covered by a test: a camera without an
image size derives one from its principal point, so the calibration keeps the
picture size itself; the `lsfm_analyzer` package imported `lsfm` when imported.

Checks: the `lsfm_analyzer`, `lsfm` and `libs/lfd/python` Bazel tests, ruff,
typecheck-py, format-check-cpp, license-check, task-format-check, adr-check and
`openspec validate --all --strict` pass.
