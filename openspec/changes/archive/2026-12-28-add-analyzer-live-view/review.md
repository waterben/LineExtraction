# Review

## 2026-12-28 -- openspec-verify -- f0a4bdf -- 0 CRITICAL, 0 WARNING, 1 SUGGESTION

Mode: first, because the branch was moved onto the evaluation branch and the
commit of the earlier pass is no longer an ancestor. Diff base d9c0c69.
Recommended for verify: opus (claude-opus-5-5, effort medium); this turn ran
claude-sonnet-5-6.

### CRITICAL

None.

### WARNING

None.

### SUGGESTION

- The scenario "A script and a page at once" is proven by the lock tests of
  `TestThreads` and `TestSharedSessions`, not by a detection racing a reading.

### Checks

- Tasks: all seven ticked, no `Deferred:` line. Every requirement is on a
  `Covers:` line.
- Decision log: empty and well formed. `openspec validate --strict` and
  `task-format-check` pass.
- The `analyzer-hosts` requirement this change modifies reads in the base as
  it did before the move, so the delta still holds all of it. The evaluation
  change below adds a capability of its own.
- Documents: the listed unchanged documents stay accurate.
- Reused: the move changed `README.md` and `openspec/` alone, so the checks of
  the earlier section stand.
- Left to CI: the C++ targets and the notebooks. No file under `libs/` changed.

## 2026-12-28 -- openspec-verify -- c297859 -- 0 CRITICAL, 0 WARNING, 2 SUGGESTION

Mode: first. Diff base ce08bd5: the branch is stacked on unmerged changes, so
the document lister ran against that commit, not `origin/main`. Recommended for
verify: opus (claude-opus-5-5, effort medium); this turn ran claude-sonnet-5-6.

### CRITICAL

None.

### WARNING

None.

### SUGGESTION

- The scenario "A script and a page at once" is proven by the lock tests of
  `TestThreads` and `TestSharedSessions`, not by a detection racing a reading.
- `analyzer-hosts` is modified here and the changes below this one are not all
  archived yet, so archive after them and verify again on the moved branch.

### Checks

- Tasks: all seven ticked, no `Deferred:` line. Every requirement is on a
  `Covers:` line.
- Decision log: empty and well formed. `openspec validate --strict` and
  `task-format-check` pass.
- Documents: the listed unchanged documents stay accurate.
- Run: `//python/lsfm_analyzer:all` 7 of 7, `test-browser` 188 before the last
  test was added and `TestLiveView` 7 of 7 with it, `web-check`, `lint-py`,
  `format-check-py`, `typecheck-py`, `lint-yaml`, `lint-spell`, `adr-check`,
  `hollow-tests-check`, `proposals-check`, `skill-refs-check`,
  `license-check`, `project-check`.
- Left to CI: the C++ targets and the notebooks. No file under `libs/` changed.

## 2026-12-28 -- fresh-context reviewer (task loop) -- ce08bd5.. -- WP-001..WP-003, one review of the whole branch

The reviewer ran on claude-sonnet-5-6, not the recommended opus.

- fix: a widget refused by its constructor printed a traceback when collected.
- fix: an installed tool under a built-in tool's name was left out without a
  log line.
- fix: what a listener changed during a request was not told to the page that
  asked. A `Change` now says `from_listener`.
- fix: a script's change during a match could make the page export other lines
  than the matched ones. `match_ground_truth` answers the lines it matched.
- fix: two comments described the behavior before this change.
- fix: ending one subscription twice could end another of the same listener.
