---
summary: A row of numbers per segment, from the gradients in bands beside it, that is similar for the same line in two images.
code:
  - libs/lfd/include/lfd/FeatureDescriptorLBD.hpp
  - libs/lfd/include/lfd/FeatureDescriptorOpenCVLBD.hpp
  - libs/lfd/include/lfd/LRDescriptor.hpp
  - libs/lfd/include/lfd/GenericDescriptor.hpp
thesis: changed
reports:
  - line-descriptors
---
# Line descriptors

## Idea

To find a line again in a second image, compare what lies beside it instead of the line
itself. A descriptor sums that up in a row of fixed length, so that lines of different
length can be compared by one distance.

## How it works

**LBD** (`FdcLBD`) lays bands along the segment, 9 of 7 px each by default. It turns every
gradient in them to the direction of the segment, sums the positive and the negative
parts along and across it, and weights them less the farther they are from the line. Each
band gives the mean and the deviation of the four sums, so 9 bands give 72 numbers. Means
and deviations are normalized, and large values are cut, so that a change of the light
matters little. Two rows are compared by their Euclidean distance.

**OpenCV's LBD** (`FdcOpenCVLBD`) is the binary form from `opencv_contrib`, compared by the
number of different bits.

**Left-right** (`LRDescriptor.hpp`) describes both sides of a segment on their own, and
multiplies the two distances. At the outline of an object the background changes with the
view, and the other side still fits. Its creator `FdcGenericLR` takes the offset `pos` of
the first band from the line, and only a positive one, such as 2, puts the two halves on
the two sides.

**Generic** (`FdcGeneric`) samples bands of what a helper reads, the image or its gradient.

How to call them is in the [library's README](../../libs/lfd/README.md#feature-descriptors).

## Limits

- The direction of a segment has to be the same in both images. Most detectors run
  a segment along its contrast, which gives that. The Hough detectors do not: turn
  their segments with `directedSegments` first.
- LBD does not adapt to a change of scale.
- It cannot tell lines apart that look alike, as on a facade. The
  [line graph](line-graph.md) helps there.
- On a strong change of the perspective, matches of LBD fall behind those of OpenCV's
  binary form in one sequence of ten.
- The left-right and the generic descriptors find far fewer lines again than LBD
  ([measured](../results/line-descriptors.md#left-right-and-generic-descriptors)).
- With the default `pos` of -1 both halves of a left-right descriptor read the same rows,
  so it ranks matches as the generic one does.
- The Python creators read their gradients as `float32` (`_f64`: `float64`) and do not
  check the type. An `int16` array gives a wrong descriptor, without an error.

## Since the thesis

The thesis describes the descriptors and gives no figures for them. The comparison with
OpenCV's binary form and the search over the number and the width of the bands are new.
Left-right and generic descriptors that interpolate between pixels take the value of
the border outside the image, where they extrapolated before.

## Sources

- The thesis, chapter 9.
- L. Zhang, R. Koch, "An efficient and robust line segment matching approach based on LBD
  descriptor and pairwise geometric consistency", JVCIR 24(7), 2013. The code of
  `FdcLBD` is adapted from L. Zhang's ([licenses](../LICENSES.md)).
- Z. Wang, F. Wu, Z. Hu, "MSLD: A robust descriptor for line matching", Pattern Recognition
  42(5), 2009.
