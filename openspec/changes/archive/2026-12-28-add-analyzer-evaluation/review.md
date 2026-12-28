# Review

## 2026-12-28 -- openspec-verify -- b48ba64 -- 0 CRITICAL, 0 WARNING, 1 SUGGESTION

Mode: first, because the branch was moved onto `main` and the commit of the
earlier pass is no longer an ancestor. Recommended for verify: opus
(claude-opus-5-5, effort medium); this turn ran claude-sonnet-5-6.

### CRITICAL

None.

### WARNING

None. The decisions are accepted.

### SUGGESTION

- D-007 is headed `3.3`; comparing two runs is task 3.4.

### Checks

- All tasks ticked, no `Deferred:` line, decision log well formed with nothing
  open.
- Since the earlier pass: two review findings of the pull request are fixed
  (the highlight after Match then Evaluate, with a test; the parser limits are
  no longer repeated in the library README), and the two stale sentences the
  earlier pass named are corrected.
- `check` passed (exit 0) on b48ba64 with those corrections: 3,283 Python
  tests with 16 skipped, and the Bazel tests.
- Left to CI: the CI run itself and the sanitizers, which this diff under
  `libs/` calls for before the merge.

## 2026-12-28 -- openspec-verify -- adeb8a3 -- 0 CRITICAL, 7 WARNING, 4 SUGGESTION

Mode `first`. Diff base `6d2c704`, this change's own work on a stacked branch.
Run on `claude-sonnet-5-6`; the recommendation for verify is `opus`
(`claude-opus-5-5`, effort medium).

### CRITICAL

None.

### WARNING

Each is an open decision, and `openspec-archive` refuses while one stands. Run
`openspec-walkthrough`.

- D-001 -- the moved matching compares orientations, so the application's
  results change.
- D-002 -- schema `lean` for behavior under characterization.
- D-003 -- no editing, no bundled examples, no `CoverageMeasure`.
- D-004 -- strict ground truth reading and the bounds on pairs and matches.
- D-005 -- the application keeps its two loaders, and `load_csv` is unchanged.
- D-006 -- ground truth stays when the image changes.
- D-007 -- the change in percent pairs matches by row.

### SUGGESTION

- `apps/line_analyzer/extensions/ground_truth_inspector/README.md`, step 5 of
  the basic workflow, still calls the error threshold a combined bound on end
  point distances, angles and lengths, against the new table below it.
- `refine.md`, architecture finding 1, says the old angle test is kept and put
  on the backlog; D-001 and the code compare orientations.
- D-007 is headed `3.3`; comparing two runs is task 3.4.
- `python/lsfm_analyzer/README.md`, `Evaluating against ground truth`, names
  the 32 MiB bound but not the 10 MiB a notebook view takes.

### Checked

- Every task is ticked and no `Deferred:` line is left. The spec's scenarios
  have tests, which pass. The time bound has the benchmark of task 2.5 alone,
  reused: `session.py` is unchanged since.
- The five documents the proposal names as made stale are changed.
- `openspec validate add-analyzer-evaluation --strict` and the task format
  check pass.
- `python/lsfm_analyzer/BUILD.bazel` is on no `Change:` line (task 2.5's
  `Outcome:` states it), so the full check ran: `tools.ci.targets run check`
  exited 0.
- Reused: the application build, the release build and AddressSanitizer on
  `libs/algorithm`; nothing under `libs/` or `apps/` changed since `66db29e`.
- Left to CI: the pull request's own run. More than 500 lines changed under
  `libs/`, so run the sanitizers before the merge:
  `gh workflow run sanitizers.yml --ref claude/analyzer-step-5 -f sanitizer=all`.

## 2026-12-28 -- fresh-context reviewer (task loop) -- e8c426c.. -- WP-003 The page shows the evaluation

- fix: after a refused threshold or with every check off, a valid value did not
  measure again.
- fix: the percent changes were computed once per visible row.
- fix: a too large ground truth file closed the connection with a message
  about the image.

## 2026-12-28 -- fresh-context reviewer (task loop) -- 4a049a4.. -- WP-002 The session evaluates against ground truth

No finding. At the pair bound, naming the pairs can take about 1.2 GB for
input made to do so.

## 2026-12-28 -- fresh-context reviewer (task loop) -- 1d02e4b.. -- WP-001 The library matches, counts and reads ground truth

No finding. The bounds on pairs and matches are the session's, in the next
work package.
