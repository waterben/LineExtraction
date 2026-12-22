# Review

## 2026-12-22 -- openspec-verify -- 21bbfae01334307663b1fc3ca2de86f243ca9f70 -- 0 CRITICAL, 0 WARNING, 0 SUGGESTION

Mode `delta`: one earlier pass, at ebece754. Checked by the run itself, on the
delta alone: `searchReach()`, its two callers and three test cases.

CRITICAL: none. WARNING: none. SUGGESTION: none.

Earlier findings that no longer stand:

- The trim box half a pixel too small: both functions trim to `searchSteps_` plus
  0.5, and `FindsABorderEdgeFromALineJustOutside` covers -2.4 rows and 1.4 columns
  past the width. Both fail with the margin of the earlier pass.
- The doc comment baseline is on the `Change:` line of task 1.1 now.

Run on this tree: `bazel test //libs/edge/... //libs/lsd/...` (19 of 19),
AddressSanitizer on `//libs/edge:test_line_tracer`, the doc check of
`line_tracer.hpp` and `task-format-check` pass. The affected documents are as the
earlier pass graded them; the delta touches none.

Left to CI: `make check`, the build of `apps/line_analyzer` and
`evaluation/performance`, and the tree merged with `origin/main`.

## 2026-12-22 -- openspec-verify -- ebece7549c617549b1006ca4fb56c7e35325eaf2 -- 0 CRITICAL, 1 WARNING, 1 SUGGESTION

Mode `first`: no earlier pass. Recommended for verify: opus (claude-opus-5-5,
effort medium); this turn runs claude-opus-5-6, effort unknown.

CRITICAL: none.

WARNING:

- `libs/edge/include/edge/line_tracer.hpp:501` and `:515` (`trimLine`,
  `trimSegment`): lines are trimmed to the image plus `edge_Search_steps`, but
  `searchAcross` rounds a position first, so its reach is half a pixel more. A
  line in that half pixel outside the image finds nothing, against the
  proposal's "one just outside the image still finds the edge within its reach"
  and the comment "whose search can reach the image". On a 50 x 40 map with an
  edge along row 0 and 2 search steps, the segment at y = -2.4 takes 0 pixels
  through `traceBinary` and 50 through `traceBinaryTrimmed`; so does y = 41.4
  for the last row. With 0 steps the same happens between -0.5 and 0. Slanted
  segments lose up to a few pixels at the border. A margin of
  `searchSteps_ + 0.5` closed the gap in a scratch copy: over about 600,000
  random segments per float type the two overloads then differ by at most one
  pixel. No pixel is taken wrongly, and the old box was smaller still, so this
  is no regression. `FindsABorderEdgeFromALineJustOutside` tests -2 and -3 only.

SUGGESTION:

- `tasks.md`, task 1.1: `tools/cpp/doc-comments-baseline.txt` changed but is on
  no `Change:` line; only the `Outcome:` names it.

What was checked:

- Completeness: the four tasks are ticked, and no `Deferred:` line is left.
- Correctness: every test a `Test:` line names exists and asserts what the line
  says. The change is on `poc` and has no spec deltas to cover. The outcomes
  answer the proposal's question with yes.
- Coherence: the code follows the Decisions section, but for the warning above.
  No document the lister shows as `unchanged` describes the old behavior, and
  the backlog loses four items and gains one, as the Impact list says.
- The fixes since the task review: over the same random segments, on a map full
  of edge pixels, `traceBinary` never took more pixels than the untrimmed trace,
  so `trimSegment` no longer moves a segment outside the image onto it.
- The decision log: there is no `decisions.md`.
- Run in this pass: `openspec validate fix-line-tracer --strict` and
  `task-format-check` pass.
- Reused, as recorded for this tree: `bazel test //libs/edge/... //libs/lsd/...`
  (19 of 19), AddressSanitizer on `//libs/edge:test_line_tracer`, clang-tidy on
  both test files, `format-check-cpp` and `lint-spell`. The full
  `tools.cpp.doc_comments` run, finished during this pass, exits 0.

Left to CI: `make check`, which the unplanned baseline path calls for; the check
of that file itself passes. With it, the build of the consumers outside
`libs/edge` and `libs/lsd`: `apps/line_analyzer` and `evaluation/performance`.
The branch is 7 commits behind `origin/main` (582b54b), which merges without a
conflict; the merged tree was not built or tested.

## 2026-12-22 -- fresh-context reviewer (task loop) -- ef676e17d81f0380a3b41df1325b88b33a3c06c4.. -- WP-001 Trace the edge a line runs along

- `fix`, medium, `libs/edge/include/edge/line_tracer.hpp` (`trimSegment`): a
  `LineSegment` that ends before the image was moved to the image's border by
  `trim2Box`, and with both ends inclusive took and cleared one edge pixel there.
  Fixed: the trimmed range must overlap the segment's own;
  `LineTracerTest.IgnoresASegmentOutsideTheImage` covers it.
- `fix`, low, `proposal.md`: the traced end pixel and the corrected normal of the
  `traceDirmap` overloads without indexes were not named. Fixed.
- `fix`, low, `proposal.md`: the old search existed 12 times, not 8, and a line
  just outside the image found no edge within its search width. Fixed: the count
  is right, and lines are trimmed to the image plus the search width;
  `LineTracerTest.FindsABorderEdgeFromALineJustOutside` covers it.
