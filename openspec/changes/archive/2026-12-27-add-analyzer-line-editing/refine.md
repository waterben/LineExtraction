# Refine

## 2026-12-27 -- architecture

- `Session.profile` builds its segment from the end points alone
  (`python/lsfm_analyzer/session.py`), so the sampling side would turn with
  Flip direction. Task 1.1 builds the segment from the line's own normal.
- A view's refresh detects again (`web/viewer.ts`, `reload`), which would drop
  steps made from Python. The hosts delta now says it detects only where the
  session holds no lines; task 3.1 does it.
- Tools run Python code. No request carries code, and the web server takes
  tools only from installed packages, so the server's surface does not grow.

## 2026-12-27 -- readiness

No toolchain, dependency or recorded-contract change is planned. The `Test:`
files that exist pass today and get new tests, the others are new. Grants:
none, from the workflow.

Verdict: ready: unattended
