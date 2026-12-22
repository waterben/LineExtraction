# Decisions

## D-001 -- 2026-12-22 -- 2.3 Suppress strong responses along their own direction -- accepted
What: a pixel on a diagonal that ties with its lower neighbor counts as the maximum where a gradient component lies at a limit of its integer type, and only there.
Why: with the overflow gone, a diagonal edge of full contrast behind a 7-tap Sobel had no edge pixel left: its responses saturate over several pixels, and the diagonal comparison is strict on both sides. The overflow had hidden that by taking the edge for a vertical one, whose comparison accepts a tie. Accepting every diagonal tie finds the same edges, but changes the results of a 3-tap Sobel too (`LsdCC` on `office.png` 535 to 544 segments); leaving it strict loses edges that `main` finds.
Reviewed: 2026-12-22 -- Ben: "Yes, is fine", to keeping the first tied pixel and merging once CI is green
