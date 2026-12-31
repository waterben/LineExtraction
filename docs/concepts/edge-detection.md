---
summary: From a gradient or a Laplacian to edge pixels, by thinning and thresholds.
code:
  - libs/imgproc/include/imgproc/derivative_gradient.hpp
  - libs/imgproc/include/imgproc/laplace.hpp
  - libs/edge/include/edge/nms.hpp
  - libs/edge/include/edge/zc.hpp
  - libs/edge/include/edge/hysteresis.hpp
thesis: changed
reports:
  - edge-pixels
  - finite-math
  - header-defects
  - thesis-runtime
  - thesis-tables
not_measured: No scores of the edge pixels against marked edges.
---
# Edge detection and zero crossings

## Idea

An edge is where the brightness changes fastest. There the first derivative has a
maximum, and the second derivative changes its sign.

## How it works

With the first derivative, a gradient (`DerivativeGradient` with Sobel, Scharr or
other filters) gives magnitude and direction. `NonMaximaSuppression` keeps the pixels
that are largest across the edge, above a lower threshold, and marks those above the
upper one as seeds.

With the second derivative, a Laplacian (`LaplaceSimple`, `LoG`) gives a signed
response. `ZeroCrossing` keeps the pixels where the sign changes by a step above the
threshold.

In both, hysteresis keeps the pixels that connect to a seed. The result is a map of
directions, which [edge linking](line-detectors.md) follows.

## Limits

- A second derivative is more sensitive to noise than a first one.
- A response that only touches zero is no crossing.
- Zero crossings have no direction of their own. A gradient gives one.
- Thresholds are shares of the largest response. A preset tuned for one gradient does
  not suit another.

## Since the thesis

Zero crossings that step over a zero are found, and a response that only touches zero
is no crossing any more. Sobel kernels of 7 taps or more are scaled, so that strong
edges no longer saturate.

## Sources

- The thesis, chapter 6, "Edge Region Thinning" and "Zero Crossing".
- J. Canny, "A computational approach to edge detection", IEEE PAMI 8(6), 1986.
- D. Marr, E. Hildreth, "Theory of edge detection", Proceedings of the Royal Society B
  207, 1980.
