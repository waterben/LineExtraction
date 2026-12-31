# Review

## 2026-12-27 -- openspec-verify -- deecc7f -- 0 CRITICAL, 0 WARNING, 0 SUGGESTION

Mode: final, since b8c09e5, run in the main conversation.

- D-001, D-002 and D-003 are accepted, so the three earlier warnings are gone.
- The one code change since, Save CSV staying off while an edit is unanswered,
  has a browser test that failed before it.
- No affected document reads as stale.

Checks: task-format-check and `openspec validate --strict` pass. The analyzer
tests and the 83 browser tests passed on d065b73 and no code changed since.
Left to CI: the C++ checks and builds, the license check and the notebooks; no
C++ changed.

## 2026-12-27 -- openspec-verify -- b8c09e5 -- 0 CRITICAL, 3 WARNING, 0 SUGGESTION

Mode: delta, since 3af0099, run in the main conversation.

- Fixed: the flip test asserts its steps; a refused pending move no longer
  takes an earlier step with it under Undo; the refresh scenario runs a tool;
  `set_line` takes the library's normal; `Tool.tab` says where the page shows
  a tool; `test_wheel.py` is on its task's `Change:` line.
- WARNING: D-001, D-002 and D-003 are open. `openspec-walkthrough` reviews
  them, and the change stays unarchived until then.

Checks on b8c09e5: the six `lsfm_analyzer` Bazel tests, the 82 browser tests,
web-check, hollow-tests-check, lint, format-check-py, typecheck-py,
task-format-check and `openspec validate --strict` pass. Left to CI: the C++
checks and builds, the license check and the notebooks; no C++ changed.

## 2026-12-27 -- openspec-verify -- 3af0099 -- 1 CRITICAL, 6 WARNING, 2 SUGGESTION

Mode: first. Base: `origin/main` (7f2f3f1). All tasks are ticked, every
`Covers:` name is a requirement and every requirement is covered. The strict
validation and `task-format-check` pass. No affected document reads as stale.

### CRITICAL

- `python/lsfm_analyzer/tests/test_tools.py:474`
  `test_every_detected_line_passes_through_a_tool` has no assertion, so
  `hollow-tests-check`, a step of the gate, fails. Assert on the result.

### WARNING

- `python/lsfm_analyzer/web/viewer.ts:2049` (and `:2042` for the flips, `keep`
  at `:1985`): a pending move that was refused is still sent ahead of Undo.
  The move fails and Undo then takes back an earlier step the person had kept,
  with no redo. Reproduced in Chromium: flip, end move of -1000, Undo leaves
  no step.
- `python/lsfm_analyzer/tests/test_browser.py:1750`: the hosts scenario "A tool
  run from Python is shown" has no test that runs a tool; this one moves a line
  and reads the steps from the session, not from the view.
- `python/lsfm_analyzer/session.py:835`: `set_line` computes the normal by hand
  where `LineSegment_f64.from_endpoints` gives it, as `Lines` does
  (review priority: no reimplementation of what the library has).
- D-001 (a pending move is kept when another line is selected) is open:
  `openspec-walkthrough`.
- D-002 (a new detection drops the steps) is open: `openspec-walkthrough`.
- D-003 (ends move from the first point towards the second) is open:
  `openspec-walkthrough`.

### SUGGESTION

- `python/lsfm_analyzer/tools.py:331`: `Tool.tab` is documented as the tab that
  holds a tool's controls, but the page shows every added tool in `Tools`
  (`python/lsfm_analyzer/web/viewer.ts:2111`). Say so, or drop the promise.
- `tasks.md`: `tests/test_wheel.py` changed but is on no `Change:` line, which
  is a cause for `make check`; see the checks below.

### Checks

Run on 3af0099: `bazel test //python/lsfm_analyzer:all` (6 targets),
`test-browser` (81), `test-py`, `typecheck-py`, `lint`, `format-check`,
`web-check`, `agents-check`, `openspec-validate` and the other contract checks
of the `test` step pass, except `hollow-tests-check`. A `make check` was stopped
during `typecheck-cpp`, as the branch changes no C++. Left to CI:
`typecheck-cpp`, `doc-check-cpp`, `test-cpp`, `license-check`, `core-build`,
`test-notebooks`, `build-cpp` and `docs-cpp`.

## 2026-12-27 -- fresh-context reviewer (task loop) -- c406798.. -- WP-003 The page edits lines and runs tools

- fix: moving stayed possible while an undo or a tool run was unanswered, so a
  move could reach another line. The controls wait for the answer now.
- fix: another view's edit left a pending move and its preview standing. The
  move is dropped where its line changed.
- Left as it is: a Keep sent before a second view's page has heard of a new
  detection moves the line of the same number; Undo takes it back.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 5d5669f.. -- WP-002 Tools plug into a session

- fix: a tool could return a normal that does not belong to its end points, and
  a later move then rebuilt another line from it. Such a normal is refused.
- fix: the normal of a line of end points was computed in NumPy. It comes from
  the library's segment.

## 2026-12-27 -- fresh-context reviewer (task loop) -- cf5f30c.. -- WP-001 Lines are changed in steps

- fix: `refresh()` and the README said that a step made from Python shows after
  `refresh()`, which the view does not do yet. Both say what it does now; the
  page task changes the view and the text together.
- decide: the ends of a move followed the direction of the normal, so a flipped
  line reversed them. They now move from the first point towards the second
  (D-003).
- For the page: a second view drops its selection on `sync()` although the
  widget keeps it. Carried into the page task.
