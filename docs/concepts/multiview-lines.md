---
summary: Builds a 3D line from its segments in two or more views with known cameras.
code:
  - libs/geometry/include/geometry/multiview.hpp
thesis: new
reports:
  - multiview-lines
---
# 3D lines from several views

## Idea

A segment in a picture and the center of its camera span a plane, and the 3D line lies
in it. The planes of two views meet in that line. More views give more planes than
needed, and the line that fits them all best averages out the errors of the single
segments.

## How it works

`MultiviewStereo` is given the cameras, with their poses in one world frame. A track is
the list of one line's observations, each a camera and the segment seen by it.

1. Each observation gives the plane through the camera center and the segment's line.
2. The direction of the 3D line is the one most nearly square to all plane normals: the
   right singular vector of the smallest singular value of the matrix of the normals.
3. A point of the line is the least-squares solution of the plane equations.
4. For a segment, the rays of all observed end points are projected onto that line, and
   the segment spans them all.

With two views this is the intersection of two planes, as in `StereoPlane` of
[stereo lines](stereo-lines.md). In Python the class is `le_geometry.MultiviewStereo_f64`.

```python
import le_geometry

stereo = le_geometry.MultiviewStereo_f64(cameras)  # a list of Camera_f64
segment = stereo.triangulate_segment([(0, seen_by_0), (2, seen_by_2), (5, seen_by_5)])
```

## Limits

- It does not find the matches: the tracks come from the caller.
- Every observation weighs the same, however long its segment is, and a wrong one is not
  detected or left out.
- A line in one plane with all camera centers, such as a horizontal line at the height of
  cameras that stand side by side, has no unique answer. It is not detected, and the
  result is meaningless.
- One observed end point far off stretches the segment.
- The cameras stay as given. It refines neither poses nor lines against the pictures.

## Since the thesis

The thesis reconstructs lines from stereo pairs. Several views are new.

## Sources

- A. Bartoli, P. Sturm, "The 3D line motion matrix and alignment of line
  reconstructions", International Journal of Computer Vision 57(3), 2004.
