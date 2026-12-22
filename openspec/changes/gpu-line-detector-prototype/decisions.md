# Decisions

## D-001 -- 2026-12-22 -- proposal -- open
What: accurate enough means, on York Urban at 10 pixels, a pooled F1 at most 0.005 and a pooled recall at most 0.02 below `LsdCC`'s, with the default and with the adaptive parameters.
Why: the question was which tolerance counts as close to the CPU version. `LsdCC` reaches a pooled F1 of 0.065 and 0.171 there, so 0.005 is smaller than the difference between `LsdCC` and `LsdEDLZ`, the next detector.

## D-002 -- 2026-12-22 -- proposal -- open
What: the prototype is merged as private code of `libs/gpu` with its tests, not kept on a branch.
Why: the question was where a prototype lives. Merged, the detector built later starts from tested kernels; private, it promises nothing.

## D-003 -- 2026-12-22 -- proposal -- open
What: the prototype follows `LsdCC` with its default flags and no gap search, and has no false-alarm test. `LsdCP` is covered by the design only.
Why: the question was what the prototype must contain. The chains are the uncertain part and both detectors need them; neither detector has a false-alarm test today, although the milestone plan names one.

## D-004 -- 2026-12-22 -- 1.2 Link edge pixels into ordered chains by local rules -- open
What: on a diagonal a pixel links to the pixels beside the straight one first, and the ordered chain then loses every second corner of a run.
Why: going straight first, as `LsdCC` does, cut diagonal edges two pixels wide into short pieces, because nothing marks the second row as used: a 35 degree edge gave 18 chains instead of 1. A thinning of the edge map before the linking would need a choice between two pixels that both want to go; in an ordered chain the position decides it.
