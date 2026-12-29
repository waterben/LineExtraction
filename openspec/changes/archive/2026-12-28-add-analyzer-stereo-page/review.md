# Review

## 2026-12-28 -- author's own pass -- no fresh-context review

Found and fixed while testing in a browser: a line without a match offered to
remove one; the connectors of hundreds of matches hid the pictures; the 3D
lines were drawn too small.

Checks: the `lsfm_analyzer` Bazel tests, the browser tests, ruff,
typecheck-py, web-check, docs-pages-check, adr-check, license-check,
task-format-check and `openspec validate --all --strict` pass.
