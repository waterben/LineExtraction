# Proposal

## Why

The step that turns the infinite lines of a Hough transform into line segments
has four defects:

- `LineTracer` looks for an edge pixel beside a line's position along the
  line's main axis, not across it. A Hough line that rounds to the row beside a
  horizontal edge traces nothing: with the default `hough_rho` of 1.5, `LsdLd`
  finds no segment on a clean edge in row 99 of a 200 x 200 image.
- It passes a line's number as the third argument of `EdgeSegment`, which is
  the flags. Every odd line counts as reversed and every `id()` is 0.
- With `LD_TRACER_DIRMAP` and the 8-direction tracer, the default of `LsdLd`
  and `LsdLdES`, it follows only edges whose gradient points the way of the
  line's normal. A Hough line's normal points one way whatever the contrast.
- `LsdLdES` holds two edge sources. A value both know, such as `nms_th_low`,
  reaches only its own source when it is set by name or through a constructor
  that takes options, and `imageData()` returns the maps of the line detector
  rather than the ones it traced.

## What Changes

- `LineTracer` searches across the line: `edge_Search_steps` positions to
  either side, nearest first. Positions outside the image are skipped, so a line
  is followed over the whole image instead of stopping `edge_Search_steps`
  pixels before each border, and one just outside the image still finds the edge
  within its reach. **The segments of `LsdLd`, `LsdLdES` and `LsdHough`
  change.**
- A traced `LineSegment` includes the pixel at its end, which the tracer left
  out, and an end within 0.001 of a pixel counts as that pixel.
- An `EdgeSegment` of the tracer carries its line's number as `id()` and
  `ES_NONE` as its flags. **The direction of many segments turns around**: every
  segment now runs the way its line does. Before, those of odd lines were
  reversed, and those of an infinite line ran toward the larger coordinate.
- The direction map tracer compares orientations, not directions, so it follows
  an edge of either contrast. It accepts maps with 4 or 8 directions, whatever
  the tracer's own `DM`. The `traceDirmap` overloads without indexes quantize
  the line's normal as the others do; they mirrored it, and so rejected
  diagonal edges.
- A value both edge sources of `LsdLdES` know reaches both when it is set by
  name, and `imageData()` returns the gradient, direction and edge maps of the
  source that was traced.

Non-goals: `LsdHoughP`, which uses OpenCV's own segments and no tracer; the
`tracePoints` overloads of `LineTracer`, several of which compile in no program,
which go on the backlog; the evaluation run and preset tuning the backlog
already asks for.

## Question

Do the four defects reproduce in tests that fail before their fix and pass
after it, with every other test of `libs/edge` and `libs/lsd` unchanged? Yes is
the answer that lands the change.

## Impact

- `libs/edge/include/edge/line_tracer.hpp`,
  `libs/lsd/include/lsd/lsd_ld.hpp` and their tests.
- Consumers whose results move: `LsdLd`, `LsdLdES`, `LsdHough`, the performance
  evaluation's `Lsd Hough` entry and the line analyzer's `LSD HOUGH`. No
  recorded score or preset of theirs exists in the repository.
- `docs/internal/backlog.md` loses the four items this change completes and
  gains the `tracePoints` one. `libs/edge/README.md` and `libs/lsd/README.md`
  name the files only and stay accurate.
- Lister terms: `LineTracer`, `LsdLd`, `LsdLdES`, `LsdHough`,
  `edge_Search_steps`, `LD_TRACER_DIRMAP`

## Decisions

- The search, the test of a pixel and the grouping into segments each exist
  once in `LineTracer`. Today they are written out for every combination of
  axis, map and output, and the first two defects sit in every copy: 12 for the
  search, 24 for the segments.
- The search checks each position against the image, and lines are trimmed to
  the image plus the search's reach instead of minus it: the smaller box let a
  line round to the first row past the image, and cut every segment short at the
  borders. A segment that ends before the image takes nothing, which needs a
  check of its own, since `trim2Box` moves such a segment to the box's border.
- The line's position is computed from its start and the step count, and
  rounded on both axes, because adding up a step of nearly 1 and truncating
  visits a column twice or skips one.
- Orientations are compared modulo 180 degrees with the tolerance of 45 degrees
  the tracer had. A pixel the direction map does not mark never matches.
- `LsdLdES` keeps both sources reachable one by one through `lineDetector()`
  and `edgeSource()`; only setting by name writes both.
- Profile balanced: the change moves computed results, so the review runs on
  the stronger model.
