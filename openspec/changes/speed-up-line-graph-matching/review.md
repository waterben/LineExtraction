# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 171827c.. -- WP-001 Match the same segments in less time

No defect in the matching. Three findings, all `fix`, all fixed in this commit:

- `fix` (medium) `tasks.md`, Outcome of 1.3: 291 to 147 ms is 1.98 times as fast, so "yes" does not follow from "at most half". Choosing the candidates got a little faster since, the times were measured again, and the Outcome says how close it is.
- `fix` (low) `libs/lfd/tests/test_line_graph_matcher.cpp`, `AgreesWithADirectCalculation`: its comparison between numbers of threads leaves out the graph descriptor and the choice of candidates and neighbors. `GivesTheSameMatchesOnAnyNumberOfThreads` compares them with the default settings.
- `fix` (low) `libs/lfd/include/lfd/LineGraphDescriptor.hpp`: the comment said that an exception must not leave a parallel loop, but OpenCV passes it on. It gives the real reason now.
