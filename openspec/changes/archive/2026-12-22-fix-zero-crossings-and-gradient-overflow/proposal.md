# Proposal

## Why

Five defects of the CPU zero crossings, gradients and non-maximum suppression
lose edges, report wrong ones, or read and write outside their memory. Each was
reproduced on `main` before this was written:

- `zc_base` (`edge/zc.hpp`) ignores a crossing next to two zeros in a row. Below
  a pixel it looks at both rows; to the right it looks at the first column
  twice, so it drops every crossing from minus to plus over a single zero
  column. The same image transposed gives the edge.
- The loops of `FastZC`, `PreciseZC` and `zc_base` read outside the image for an
  `nms_border` of 0 (for `zc_base` also of 1), and for one that covers the image
  the row loop starts past the last row and never meets its end condition.
- `FastZC::processN` takes the lower neighbor at `round(ys * cols)` instead of
  `round(ys) * cols`. For a gradient at 45 degrees over 13 columns it reads 4
  pixels away from the neighbor. `EdgeSourceLAPLACE` uses it with `es_dir_ops` 2.
- `DerivativeGradient` defaults to an `int` magnitude and to `Magnitude`, whose
  `cv::sqrt` takes the `int` image for a `double` one: it reads and writes past
  the end, and gradients of 3 and 4 give 655360 and 528744448 instead of 5.
- `FastNMS8` and `FastNMS4` overflow `int` for a response above 27145, which a
  7-tap Sobel reaches on an 8-bit image; `LsdCC`, `LsdFBW` and `LsdBurns` carry
  copies of the same comparison. The squared magnitude overflows as well where
  both responses are -32768: it becomes negative there, and the edge is lost.

## What Changes

- `zc_base` looks at the second pixel to the right, as it does below. **The edges
  `EdgeSourceLAPLACE` finds without a direction option change**, and so do those
  of every other caller of `ZeroCrossing` that passes no gradient.
- The zero crossings keep a border of at least the pixels their neighbor reads
  need (1, and 2 to the right and below for `zc_base`), and report no edge for an
  image the border covers. A border of 2 or more, and with a gradient one of 1 or
  more, gives the results it gave before.
- `FastZC::processN` reads the neighbor the gradient points to. **The edges of
  `EdgeSourceLAPLACE` with `es_dir_ops` 2 change.**
- `Magnitude` computes an integer magnitude without `cv::sqrt`, truncated as its
  scalar form does. `DerivativeGradient` keeps its defaults, which now work.
- The suppressions and the three detectors share one comparison of a gradient
  with the 22.5 and 67.5 degree lines, computed in 64 bits for integers. The
  squared magnitude of two `short` responses saturates. **With an
  integer magnitude, results change only where a response exceeds 27145.** With a
  floating-point one, `FastNMS4` and the detectors can class a gradient that lies
  almost on the 22.5 degree line differently, as the Decisions say.
- Across a diagonal edge whose responses saturate, the first of the pixels that
  share the largest magnitude is the edge. All of them were dropped once their
  direction was right, since a diagonal, unlike a row or a column, accepts no tie.

Non-goals: the GPU code, which is on another branch and copies some of this
behavior; the line tracer; the range and the thresholds of a gradient whose
responses saturate `short`; whether a Laplacian that only touches zero, as minus,
zero, minus, is a crossing. The last two go on the backlog.

## Question

Does each defect reproduce in a test that fails before its fix and passes after
it, with every other test of `libs/imgproc`, `libs/edge` and `libs/lsd` unchanged
and `LsdCC` no slower than the noise of its benchmark? Yes is the answer that
lands the change.

## Impact

- `libs/edge/include/edge/zc.hpp`, `libs/edge/include/edge/nms.hpp`,
  `libs/imgproc/include/imgproc/magnitude.hpp`,
  `libs/lsd/include/lsd/lsd_cc_base.hpp`, `libs/lsd/include/lsd/lsd_fbw.hpp`,
  `libs/lsd/include/lsd/lsd_burns.hpp` and their tests.
- Consumers whose results move: `EdgeSourceLAPLACE` and the detectors on top of
  it, the zero crossing entries of the performance and thesis evaluations and of
  the line analyzer; every detector on a 7-tap Sobel.
- Made stale: `docs/internal/backlog.md`, whose item on the borders of the zero
  crossing detectors is done. It gains the two items named under the non-goals.
- `libs/edge/README.md`, `libs/imgproc/README.md`, `libs/lsd/README.md` and
  `apps/line_analyzer/README.md` stay accurate.
- Lister terms: `nms_border`, `zc_base`, `FastZC`, `PreciseZC`, `FastNMS8`,
  `FastNMS4`, `DerivativeGradient`, `EdgeSourceLAPLACE`, `Magnitude`,
  `QuadraticMagnitude`

## Decisions

- `zc_base` keeps separate bounds: 1 above and to the left, 2 below and to the
  right. A border of 1 so keeps the first row and column it searched before. It
  no longer searches the second to last ones, where the read of the second pixel
  leaves the row or the image.
- `PreciseZC` gets the border fix with `FastZC`: it takes the same `nms_border`
  and has the same loops.
- `Magnitude` is made to work with integers instead of refusing them at compile
  time or changing a default: no caller breaks, and the scalar form of the class
  already defines the result.
- One shared comparison replaces five copies, so they cannot diverge again.
  `FastNMS4` and the three detectors truncated the 22.5 degree line to `int` also
  for a floating-point magnitude, which overflows above 158217 and moves the line
  by less than one unit in 2^15; they now compute as `FastNMS8` does.
- The squared magnitude is part of this change because the edge of a dark corner
  stays lost behind a 7-tap Sobel without it.
- Profile balanced: a small change across three libraries that moves computed
  results, so the reviews run on the stronger model.
