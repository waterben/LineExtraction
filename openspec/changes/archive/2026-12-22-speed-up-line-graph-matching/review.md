# Review

## 2026-12-22 -- openspec-verify -- 05e0019 -- no finding (mode first)

- Completeness: all five tasks are ticked, none has a deferred check.
- Correctness: no spec deltas on this schema. The tests the tasks name exist and passed on this state; the question is answered in the Outcome of 1.3, with how close the one-thread time is to the mark.
- Coherence: the code follows the Decisions. Of the documents that name a changed path or term, `evaluation/python/README.md`, `libs/lsd/README.md` and the other unchanged ones say nothing of the matcher's time or calls, and stay right.
- Whole branch: the index of each write in the innermost loop stays below the number of candidates, the quick tests keep what rounding could decide, and each block of rows writes its own part only.
- Decision log: none.
- Checks: strict validation, task format, core build, header documentation and API reference pass. Left to CI: `make check` as a whole. Not covered anywhere on a pull request: the sanitizers. ThreadSanitizer would not see the shared work, since it needs OpenCV on one thread.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 171827c.. -- WP-001 Match the same segments in less time

No defect in the matching. Three findings, all `fix`, all fixed in this commit:

- `fix` (medium) `tasks.md`, Outcome of 1.3: 291 to 147 ms is 1.98 times as fast, so "yes" does not follow from "at most half". Choosing the candidates got a little faster since, the times were measured again, and the Outcome says how close it is.
- `fix` (low) `libs/lfd/tests/test_line_graph_matcher.cpp`, `AgreesWithADirectCalculation`: its comparison between numbers of threads leaves out the graph descriptor and the choice of candidates and neighbors. `GivesTheSameMatchesOnAnyNumberOfThreads` compares them with the default settings.
- `fix` (low) `libs/lfd/include/lfd/LineGraphDescriptor.hpp`: the comment said that an exception must not leave a parallel loop, but OpenCV passes it on. It gives the real reason now.
