---
summary: Match the lines of two pictures, and cut the planes through each camera and its image line to get 3D lines.
code:
  - python/lsfm_analyzer/pair.py
  - python/lsfm_analyzer/web/pairparts.ts
  - python/lsfm/reconstruction.py
  - libs/geometry/include/geometry/stereo.hpp
  - libs/geometry/include/geometry/stereocv.hpp
thesis: changed
reports:
  - stereo-lines
  - reconstruction-benchmark
not_measured: Pairs that are not rectified have tests with known lines, but no scores on photos.
---
# Matching lines of two pictures and 3D lines

## Idea

A straight edge in space is a line in each picture of it. Find which line of one
picture shows the same edge as which of the other. With calibrated cameras, each
image line and its camera span a plane, and the two planes of a match cut in the
edge.

## How it works

`lsfm_analyzer.Pair` holds a session per picture and matches their lines with one
of four matchers of the library: LBD descriptors alone (`lbd`), the layout of the
candidates to each other (`pairwise`, `PairwiseLineMatcher`), the neighborhood
in the graph of connected lines (`graph`, `LineGraphMatcher`), or rows and
disparity of a rectified pair (`stereo`, `StereoLineFilter`). Each line is in one
match at most.

`le_geometry.StereoPlane` cuts the two planes. The ends of a 3D line are the
outermost points that the rays through the ends of both image lines reach. A
match gets no 3D line if in one picture the line lies within 5° of its epipolar
line, where the depth is open, or if the line would be behind a camera. How to
call it is in the
[analyzer's README](../../python/lsfm_analyzer/README.md#two-pictures-matching-and-3d-lines).

In a browser or a notebook, the two pictures lie side by side with their
matches, which are removed and joined by hand, and the 3D lines can be turned;
see [there](../../python/lsfm_analyzer/README.md#in-the-browser).

## Limits

- Two pictures, and the cameras have to be known: nothing estimates a
  calibration or a pose, and nothing rectifies a pair.
- A line along the epipolar line has no depth, so a rectified pair gives no 3D
  line for a level edge.
- A wrong match can give a line at a wrong depth: nothing checks a 3D line
  against a third view.
- The matcher defaults were chosen on the scenes of the report.

## Since the thesis

The thesis describes helpers that reconstruct 3D lines from a stereo pair in
Python. The pair with its choice of matchers, editing matches by hand, the
least angle to the epipolar line and the export are new.
`reconstruct_lines_stereo` named the wrong left line for most matches, which is
fixed, it applies its ratio test, which it only checked before, and it keeps a match
only if each of its lines is the other's closest candidate. `StereoPlane` gives segments for level image lines, which it refused also
where the cameras are one above the other.

## Sources

- The thesis, on reconstruction from line matches.
- L. Zhang, R. Koch, "An efficient and robust line segment matching approach based on LBD
  descriptor and pairwise geometric consistency", JVCIR 24(7), 2013.
