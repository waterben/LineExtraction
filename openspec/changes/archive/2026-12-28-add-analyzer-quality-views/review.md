# Review

## 2026-12-28 -- openspec-verify -- b5e9742 -- 0 CRITICAL, 0 WARNING, 2 SUGGESTION

Mode: first, because the branch was moved onto `main` and the commit of the
earlier pass is no longer an ancestor. Recommended for verify: opus
(claude-opus-5-5, effort medium); this turn ran claude-sonnet-5-6.

### CRITICAL

None.

### WARNING

None. The seven decisions are accepted.

### SUGGESTION

- `python/lsfm_analyzer/web/viewer.ts` (`showProfile`): it is not held to one
  request at a time, so with `full` ticked a line dragged on the canvas sends
  `profile` and `line_samples` per pointer move.
- The backlog entry this change removed also named "the image as a 3D surface".
  The proposal lists it as a non-goal, because the application has none, and
  the pull request says so.

### Checks

- Tasks: all nine ticked, no `Deferred:` line. The seven requirements are on a
  `Covers:` line; the scenario added since the first pass, "A very long line",
  is proven by `test_a_very_long_line_is_sampled_at_ten_thousand_places`.
- Decision log: well formed, nothing open. `openspec validate --strict` and
  `task-format-check` pass.
- Documents: the lister against `origin/main` shows the README files the change
  made stale as changed; the unchanged ones stay accurate.
- Reused: the checks run on this head for the pull request, no code changed
  since.
- Left to CI: `typecheck-cpp`, the other C++ tests and builds, the notebooks.

## 2026-12-27 -- openspec-verify -- 31721cf -- 0 CRITICAL, 8 WARNING, 2 SUGGESTION

Mode: first. Diff base 8404382: the branch is stacked on two unmerged changes,
so the document lister ran against that commit, not `origin/main`. Recommended
for verify: opus (claude-opus-5-5, effort medium); this turn ran
claude-sonnet-5-6.

### CRITICAL

None.

### WARNING

- `decisions.md` D-001 is open: the surface shows the mean linear Sobel
  magnitude. Review with `openspec-walkthrough`.
- D-002 is open: the best mark is the optimizer's result, not the grid's highest
  sample. `openspec-walkthrough`.
- D-003 is open: arrows are the `Gx and Gy` mode with one scale.
  `openspec-walkthrough`.
- D-004 is open: "along" plots the values on the line. `openspec-walkthrough`.
- D-005 is open: one surface style, fewer controls than the application.
  `openspec-walkthrough`.
- D-006 is open: the size limits of requests. `openspec-walkthrough`.
- D-007 is open: the page starts arrows with blocks of 8.
  `openspec-walkthrough`.
- The backlog entry removed from `docs/internal/backlog.md` named "the image as
  a 3D surface". The change does not build it (`proposal.md:32`, a non-goal)
  and `decisions.md` has no entry, so the walkthrough will not ask about
  dropping it. Record the decision, or keep that part in the backlog
  (`openspec-update`).

### SUGGESTION

- `python/lsfm_analyzer/web/viewer.ts:3176` (`showProfile`): unlike the
  cross-section and the surface it is not held to one request at a time, so
  with `full` ticked a line dragged on the canvas sends `profile` and
  `line_samples` per pointer move.
- `python/lsfm_analyzer/web/viewer.ts:3208`: the number of positions along the
  line is not bounded in the page. An end moved very far outside the image
  builds a huge list, and above ten million the refusal of `line_samples` also
  discards the profile across. Not run.

### Checks

- Tasks: all nine ticked. Every scenario of the seven requirements has a test,
  and every requirement is on a `Covers:` line. No `Deferred:` line, no
  `defaulted` decision. The decision log is well formed.
- Documents: all seven the proposal names as made stale changed. The unchanged
  ones the lister named that describe the analyzer stay accurate.
- `openspec validate --strict` and `task-format-check` pass.
- WP-001 changed `filter_binding.hpp` and `module_le_imgproc.cpp` outside its
  `Change:` lines (stated in its `Outcome:`), a cause for `make check`. Run now
  at 31721cf, all passing: `agents-check`, `lint`, the three `format-check`
  steps, `web-check`, `typecheck-py`, `test-py`, `license-check` and the
  contract checks. `bazel test` of `//libs/algorithm/...`,
  `//libs/imgproc/...`, `//libs/geometry/python/...` and
  `//python/lsfm_analyzer:all`: 42 of 42 pass (cached).
- Reused from the tasks' `Outcome:`, no file changed since: `doc-check-cpp`,
  `test-browser` (116).
- Left to CI: `typecheck-cpp`, `test-cpp` beyond the suites above,
  `core-build`, `test-notebooks`, `build-cpp`, `docs-cpp`.

## 2026-12-27 -- fresh-context reviewer (task loop) -- c1df4ee.. -- WP-003 The page shows them

- fix: a refused surface request was sent again without end.
- fix: the cross-section stood still while its position was dragged faster
  than the answers came.
- fix: arrows stayed stale after another view's change while the image was not
  shown.
- fix: arrows of single pixels could be read only zoomed far in. The page
  starts with blocks of eight pixels.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 241e66f.. -- WP-002 The session answers them

- fix (raised as decide): a surface of a very long line had no bound on the
  pixels it reads. It is refused above a thousand million.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 720a87d.. -- WP-001 The libraries sample quality, arrows and points

- fix: one infinite gradient value spoiled every arrow. A block without a
  finite mean gradient has no arrow.
- fix: the surface's sample positions were computed in `int` and could
  overflow. They are computed in double.
