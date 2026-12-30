---
summary: Moves a detected segment sideways and turns it until it follows the strongest gradient.
code:
  - libs/geometry/include/geometry/line_optimizer.hpp
  - libs/algorithm/include/algorithm/precision_optimize.hpp
thesis: changed
reports:
  - line-optimizer
  - line-refinement
---
# Line refinement

## Idea

A detector places a segment at pixel accuracy, or by a fit of a few pixels. The image
says more: the mean gradient magnitude along the line is largest where the line lies on
the edge.

## How it works

`LineOptimizer` searches over a shift across the line and a rotation about its center,
within a box, for the largest mean magnitude, sampled between pixels.
`PrecisionOptimize` wraps it for all lines of a result and offers the choice of solver, stop rule and interpolation.

The default solver is the box-constrained L-BFGS-B of LBFGS++. A build with
`--//tools/bazel/features:cppoptlib=true` uses cppoptlib, which also has BFGS and a
conjugate gradient.

The magnitude is read between the pixels with bilinear interpolation by default. Bicubic
is more accurate ([measured](../results/line-refinement.md)).

## Limits

- The end points stay where the detector put them along the line.
- It takes about 120 µs per line, which is more than the detection of the line itself.
- A start farther than the box from the edge does not reach it.

## Since the thesis

The thesis describes this search. The library solves it with LBFGS++, where it used
dlib before.

## Sources

- The thesis, chapter 8, "Line Segment Optimization".
- D. C. Liu, J. Nocedal, "On the limited memory BFGS method for large scale
  optimization", Mathematical Programming 45, 1989.
