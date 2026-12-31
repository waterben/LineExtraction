---
summary: Which segment of a second image is the same line, from descriptors, geometry and how lines lie to each other.
code:
  - libs/lfd/include/lfd/PairwiseLineMatcher.hpp
  - libs/lfd/include/lfd/GlobalRotationFilter.hpp
  - libs/lfd/include/lfd/StereoLineMatcher.hpp
  - libs/lfd/include/lfd/StereoLineFilter.hpp
  - libs/lfd/include/lfd/MotionLineMatcher.hpp
  - libs/lfd/include/lfd/MotionLineFilter.hpp
  - libs/lfd/include/lfd/FeatureMatcher.hpp
thesis: changed
reports:
  - line-matching
not_measured: The point matchers have tests, but no scores on photos.
---
# Line matching

## Idea

A [descriptor](line-descriptors.md) alone confuses lines that look alike. What else is
known narrows the choice: how two cameras stand, how the camera moved, or how the lines
lie to each other in both images.

## How it works

- **Brute force** (`FmBruteForce`) takes the nearest descriptors. A filter can cut the
  candidates first. A query without a candidate is missing from `best()`.
- **Rotation filter** (`GlobalRotationFilter`) estimates the rotation between the images
  from the directions and lengths of all lines, and rejects pairs that do not fit it. Where
  several rotations fit about as well, a pair has to fit one of them.
- **Pairwise matcher** (`PairwiseLineMatcher`) builds a graph of the candidates, connects
  those whose lines lie alike in both images, and takes the largest consistent group
  from the principal eigenvector.
- **Stereo matcher** (`StereoLineMatcher`) for rectified pairs: candidates with a
  positive disparity, a similar direction and overlapping rows, checked from both sides.
- **Motion matcher** (`MotionLineMatcher`) moves the previous lines by the expected
  movement and compares only those near by.

How matches of two calibrated pictures become 3D lines is in
[Matching lines of two pictures and 3D lines](stereo-lines.md).

## Limits

- The pairwise matcher's time and memory grow with the square of the candidates.
- A single candidate never becomes a match of the pairwise matcher: it needs others
  that agree with it.
- The stereo matcher needs rectified images.
- The motion matcher needs a rough movement.

## Since the thesis

The thesis describes these constraints and the graph method. The pairwise matcher and
the rotation filter are written new from their papers, without ARPACK. Thresholds of
the stereo and motion matchers that were ignored apply.

## Sources

- The thesis, chapter 9.
- L. Zhang, R. Koch, "An efficient and robust line segment matching approach based on LBD
  descriptor and pairwise geometric consistency", JVCIR 24(7), 2013.
- M. Leordeanu, M. Hebert, "A spectral technique for correspondence problems using
  pairwise constraints", ICCV 2005.
