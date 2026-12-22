# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted
What: accurate enough means, on York Urban at 10 pixels, a pooled F1 at most 0.005 and a pooled recall at most 0.02 below `LsdCC`'s, with the default and with the adaptive parameters.
Why: the question was which tolerance counts as close to the CPU version. With adaptive parameters `LsdCC` is 0.017 in F1 ahead of `LsdEDLZ`, the next detector in `evaluation/python/results.md`, whose numbers match a radius of 5 pixels (D-005), so 0.005 is well below the difference between two detectors.

## D-002 -- 2026-12-22 -- proposal -- defaulted
What: the prototype is merged as private code of `libs/gpu` with its tests, not kept on a branch.
Why: the question was where a prototype lives. Merged, the detector built later starts from tested kernels; private, it promises nothing.

## D-003 -- 2026-12-22 -- proposal -- defaulted
What: the prototype follows `LsdCC` with its default flags and no gap search, and has no false-alarm test. `LsdCP` is covered by the design only.
Why: the question was what the prototype must contain. The chains are the uncertain part and both detectors need them; neither detector has a false-alarm test today, although the milestone plan names one.

## D-004 -- 2026-12-22 -- 1.2 Link edge pixels into ordered chains by local rules -- defaulted
What: on a diagonal a pixel links to the pixels beside the straight one first, and the ordered chain then loses every second corner of a run.
Why: going straight first, as `LsdCC` does, cut diagonal edges two pixels wide into short pieces, because nothing marks the second row as used: a 35 degree edge gave 18 chains instead of 1. A thinning of the edge map before the linking would need a choice between two pixels that both want to go; in an ordered chain the position decides it.

## D-005 -- 2026-12-22 -- 2.1 Compare the reference with `LsdCC` on annotated images -- defaulted
What: the accuracy is reported at a match radius of 10 and of 5 pixels, and the limits of D-001 hold at both.
Why: `evaluation/python/results.md` says it matched at 10 pixels, but its numbers for `LsdCC`, a pooled F1 of 0.065 and 0.171, come out at 5. At 10 they are 0.085 and 0.219. That document is left as it is, with a note on the backlog.

## D-006 -- 2026-12-22 -- 2.1 Compare the reference with `LsdCC` on annotated images -- defaulted
What: the prototype takes a Sobel kernel of 3 or 5 taps, and the comparison runs both detectors with 5 on the two images whose adaptive profile asks for 7.
Why: with 7 taps the gradient reaches values whose products overflow the integers of `FastNMS8`, so `LsdCC` itself computes undefined directions there. The alternative, wider products in the suppression, changes a shared CPU component and is not part of this prototype.
