# Decisions

## D-001 -- 2026-12-26 -- 2.1 Parameter values that crash a detector are refused -- accepted

What: the session holds a table of bounds for the few parameters on which a detector crashes or hangs, and refuses values outside it. Other values go to the detector unchecked.
Why: the tasks plan type checks only, and a value of the right type can end the whole process, which a front end cannot recover from. The bounds are wider than any preset. A probe of random values inside them crashed and hung nothing. The other option, leaving it to the library, would need its fix first.
Reviewed: 2026-12-26 -- Ben chose "Accept, merge it when green" on the question "Accept the guard, so that PR 131 can be finished and merged?"
