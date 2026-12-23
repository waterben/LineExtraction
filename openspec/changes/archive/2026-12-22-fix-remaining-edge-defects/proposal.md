# Proposal

## Why

The backlog holds six defects of the CPU edge detection:

- `zc_base` (`edge/zc.hpp`) reports a crossing where a Laplacian only touches
  zero: minus, zero, minus counts, although the sign does not change.
- The zero crossings store the step of a crossing in the Laplacian's type. In a
  `short` Laplacian a step beyond 32767 wraps, and the crossing can be lost or
  get the wrong direction.
- A Sobel kernel of 7 taps or more saturates `short` on an 8-bit image: with 7
  taps from a step of 52 gray values on. Both components are cut off, so a strong
  edge at 20 degrees reads as one at 45, and the pixels across it tie.
  `gradientRange()`, `magnitudeRange()` and the thresholds derived from them wrap
  around: for 7 taps `gradientRange().upper` is 32128, where the response is
  163200. The suppression from a direction map drops a saturated diagonal edge.
- `AbsoluteMagnitude` ignores its magnitude type for an image. With `short`
  gradients and an `int` magnitude it returns a `CV_16S` image, which a
  `DerivativeGradient` hands to a suppression that reads it as `int`, past its end.
- The overloads of `LineTracer::tracePoints` that take indexes compile in no
  program. Those that take points compile, but compare each point with the first
  one of the segment instead of the previous one, so they cut a line every
  `edge_max_gap` pixels and find nothing longer. They drop the `id` they take, and
  the one for a part of the points numbers its segments from 0 instead of from
  that part's start.
- 4 of the 20 segments `LsdEP` finds in the image of `test_lsd_support` have the
  bright side on the right, where every other segment has it on the left.
  `EsdPattern` (`edge/edge_pattern.hpp`) cuts a chain at a corner and keeps only
  the flag for a closed loop on the pieces, where it has to keep only the one for
  the reversed order.

## What Changes

- A zero between two values of the same sign is no crossing. **The edges
  `EdgeSourceLAPLACE` finds without a direction option change**, and so do those
  of every other caller of `ZeroCrossing` that passes no gradient.
- The step of a crossing is computed in a type that holds it.
- `SobelDerivative` from 8-bit images to `short` scales a kernel of 7 taps or more
  so that the largest response fits: a step of one gray value gives 128, one of 255
  gives 32640. `max()` gives the scaled values. **The gradients, magnitudes and
  edges of every detector with `grad_kernel_size` 7 or more change**, and a
  threshold then stands for the same share of the full contrast as with 3 and 5
  taps, whose results stay as they are.
- `gradientRange()` and the largest magnitude end at the limit of the gradient type
  instead of wrapping, for the filters whose response can still exceed it. The
  largest `AbsoluteMagnitude` takes the intensity into account for both of its cases.
- `AbsoluteMagnitude` fills an image of its magnitude type.
- `LineTracer::tracePoints` keeps the overloads for points, which now split where
  two points in a row are more than `edge_max_gap` apart, accept a segment of
  `edge_min_pix` pixels as the tracing does, number the segments with the `id` and
  give positions in the points passed. **The overloads for indexes are removed.**
- The pieces of a chain that `EsdPattern` cuts at a corner keep its direction and
  are not closed. **The four segments of `LsdEP` turn around.**

Non-goals: the GPU code, which is on another branch and copies the rules of the zero
crossings; the Hough scores and presets; the descriptors and matchers; the ranges of
the Laplacians; a Sobel to `short` from images of more than 8 bits, which has to use a
floating-point gradient, as its documentation says.

## Question

Does each defect reproduce in a test that fails before its fix and passes after it,
with every other test of `libs/imgproc`, `libs/edge`, `libs/lsd` and `libs/algorithm`
unchanged? Yes is the answer that lands the change.

## Impact

- `libs/edge/include/edge/zc.hpp`, `libs/edge/include/edge/line_tracer.hpp`,
  `libs/edge/include/edge/edge_pattern.hpp`,
  `libs/imgproc/include/imgproc/derivative.hpp`,
  `libs/imgproc/include/imgproc/derivative_gradient.hpp`,
  `libs/imgproc/include/imgproc/magnitude.hpp` and their tests.
- Consumers whose results move: `EdgeSourceLAPLACE` without a direction option and the
  detectors on it; every detector on a Sobel of 7 taps or more, among them those a
  `DetectorProfile` with a precision above 70 sets up; `LsdEP`; the entries with such a
  kernel in `evaluation/thesis/src/filter_results.cpp` and
  `evaluation/performance/src/gradient.cpp`. No recorded score or
  preset uses such a kernel.
- Made stale: `docs/internal/backlog.md`, which loses the six items, and
  `libs/imgproc/README.md`, which gains the scaling of the large Sobel kernels.
- `libs/edge/README.md`, `libs/edge/python/README.md`, `libs/imgproc/python/README.md`,
  `libs/lsd/README.md`, `libs/lsd/python/README.md`, `libs/algorithm/README.md`,
  `docs/BAZEL.md`, `examples/edge/README.md`, `examples/lsd/README.md` and
  `apps/line_analyzer/extensions/precision_optimizer/README.md` stay accurate.
- Lister terms: `zc_base`, `FastZC`, `SobelDerivative`, `AbsoluteMagnitude`,
  `LineTracer`, `tracePoints`, `LsdEP`, `EsdPattern`, `grad_kernel_size`,
  `gradientRange`

## Decisions

- Touching zero is no crossing, because a crossing marks a change of sign. The two
  neighbors of the zero decide; a zero between different signs stays the crossing it
  was, at the same pixel.
- The large Sobel is scaled rather than its range cut off or its type widened. A range
  that ends at 32767 would leave the wrong directions and the ties of strong edges; a
  `float` or `int` gradient would change the type every detector is built on. Scaled,
  the response keeps 128 levels per gray value, more than the 4 of 3 taps.
- The scaling applies to 8-bit images with a `short` gradient only. A wider image type
  may hold less than its full range, and its small kernels must not change.
- The scale comes from the kernel alone, so 3 and 5 taps keep their integer kernels and
  their exact results.
- The index overloads of `tracePoints` are removed instead of repaired: no program can
  use them, and `index2Point` turns indexes into the points the others take.
- Two packages could be a pull request of their own. They stay in one because each fix is
  small, in a header of its own, and reviewed on its own.
- Profile balanced: the change moves computed results in three libraries, so the reviews
  run on the stronger model.
