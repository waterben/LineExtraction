# Review

## 2026-12-22 -- openspec-verify -- 43367388b6c719f5f81e76d82582ffb49bdb3dda -- 0 CRITICAL, 2 WARNING, 1 SUGGESTION

Mode `first`: no earlier pass. Recommended for verify: opus (claude-opus-5-5,
effort medium); this turn runs claude-opus-5-6, effort unknown.

CRITICAL: none.

WARNING:

- `evaluation/python/results.md:56` and its other `LsdHoughP` rows, with the
  `LsdHoughP` presets in `resources/presets/lsd_presets.json`: the proposal's
  Impact list names them as made stale and the branch does not change them. They
  are measurements that need a new evaluation run, which the "Hough results to
  measure again" item in `docs/internal/backlog.md` records. Name them in the
  pull request's body.
- `apps/line_analyzer/README.md:241` repeats the scores of the `LsdHoughP`
  presets (0.034, 0.024, 0.039), so it goes stale with them, but neither the
  Impact list nor the backlog item names it. A new evaluation would then leave
  this copy behind. Add the file to both, through `openspec-update`.

SUGGESTION:

- `libs/edge/python/README.md:64` says `es.hysteresis_binary()` gives 0/255.
  `EdgeSourceI::hysteresis_binary` (`libs/edge/include/edge/edge_source.hpp:89`)
  marks edges with 1; only the suppression's own method defaults to 255. The
  mismatch predates the change, which leaves the values alone.

What was checked:

- Completeness: all 4 tasks are ticked, with an `Outcome:` each and no
  `Deferred:` line.
- Correctness: the change has no spec deltas, so no scenario needs a test. Every
  test a `Test:` line names exists, and the recorded results answer the
  proposal's question with yes. The test logs on disk agree: `test_hysteresis`
  14, `test_nms` 8, `test_zc` 7, `test_lsd_ld` 4 passed. They were read, not
  rerun.
- Coherence: the code follows each entry of the Decisions section. The lister ran
  against the fetched `origin/main` with the proposal's terms; no document it
  shows as `unchanged` describes the old behavior.
- Branch: no correctness finding in the diff, and no work package that only
  repeats evidence. `HEAD` is not behind `origin/main`.
- Decision log: none exists, and `decisions open` exits 0.
- Checks run now: `openspec validate fix-cpu-line-detector-bugs --strict` and
  `task-format-check` pass. No recorded check needed a rerun: the only `Change:`
  path of an earlier task that a later commit touches is
  `docs/internal/backlog.md`, which no test reads.
- Left to CI: `make check`. `tools/cpp/doc-comments-baseline.txt` lies outside the
  `Change:` lines, which is a cause to run it; the recorded full
  `tools.cpp.doc_comments` pass covers that file, and the pull request's gate runs
  the rest. The build of every consumer of the changed headers was still running
  when this was written, so it is no evidence here. It cannot cover
  `//evaluation/performance:eval_performance`, a consumer the Impact list names:
  the download of its BSDS500 data is refused in this environment (403).

## 2026-12-22 -- fresh-context reviewer (task loop) -- d59a485.. -- WP-002 Make the detector with its own edge source usable -- clean

## 2026-12-22 -- fresh-context reviewer (task loop) -- 4a94612.. -- WP-001 Link every edge and stay inside the image

No correctness finding in the code or the tests.

- `fix`, low: the proposal's Impact list says no document is made stale, but
  `LsdHoughP` reads the binary map, so its scores in
  `evaluation/python/results.md` and its presets in
  `resources/presets/lsd_presets.json` predate the change. Fixed: the Impact
  list names both, and the backlog has an item to measure and tune again.
