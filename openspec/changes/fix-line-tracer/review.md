# Review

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
