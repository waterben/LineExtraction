# le_geometry — Python Bindings for Geometry Library

Python bindings for the `libs/geometry` C++ library using [pybind11](https://pybind11.readthedocs.io/).

## Overview

This module provides 2D and 3D geometric primitives, drawing utilities, and line
optimization routines:

**2D Geometry:**

- **Line** — infinite line in Hesse normal form
- **LineSegment** — finite line segment (extends Line)
- **Polygon** — 2D polygon with vertex list
- **Drawing** — render line segments onto images
- **LineOptimizer** — refine segments against gradient magnitude (L-BFGS-B)
- **Line profile** — mean and deviation along a segment at sideways offsets
- **Line samples** — values at positions along a segment and offsets across it
- **Visualization helpers** — edge coloring, border padding, normalized saving

**3D Geometry:**

- **Line3** — infinite line in 3D (point + direction)
- **LineSegment3** — finite 3D line segment (extends Line3)
- **Plane** — 3D plane (point + normal)
- **Pose** — 6-DOF camera pose (translation + rotation)
- **Camera** — pinhole camera model (intrinsics + pose)
- **CameraHom** — homogeneous camera (projection matrix)
- **CameraPluecker** — Pluecker line camera (line projection)
- **Camera2P** — projects 3D lines by projecting two of their points
- **CameraCV** — projection through OpenCV (`cv::projectPoints`), no distortion

Images are passed as NumPy arrays and automatically converted to/from `cv::Mat`.

> **Standalone:** `le_geometry` has no Python-level imports.  It can be used
> independently of the other `le_*` modules.

## Quick Start

```python
import numpy as np
import le_geometry as geo

# Create a line segment from endpoints
seg = geo.LineSegment.from_endpoints(10.0, 50.0, 190.0, 50.0)
print(seg)                     # LineSegment((10, 50) -> (190, 50), len=180)
print(seg.length)              # 180.0
print(seg.start_point())       # (10.0, 50.0)
print(seg.end_point())         # (190.0, 50.0)

# Draw on an image
img = np.zeros((100, 200, 3), dtype=np.uint8)
seg.draw(img, color=[0, 255, 0], thickness=2)
```

## Line

A `Line` represents an infinite 2D line in Hesse normal form: **n · p = d**,
where _n_ is a unit normal and _d_ is the signed distance to the origin.

### Construction

```python
# Default (degenerate) line
l = geo.Line()

# From normal components and distance
l = geo.Line(normal_x=0.0, normal_y=1.0, distance=10.0)

# From normal and a point on the line
l = geo.Line(normal_x=0.0, normal_y=1.0, point_x=50.0, point_y=10.0)

# From angle (angle of normal to x-axis) and distance
l = geo.Line.from_angle(normal_angle=1.5708, distance=10.0)
```

### Properties

| Property | Type | Description |
|----------|------|-------------|
| `normal_x` | float | X-component of unit normal |
| `normal_y` | float | Y-component of unit normal |
| `origin_dist` | float | Signed perpendicular distance to origin |
| `normal_angle` | float | Angle of normal vector (radians, [-π, π)) |
| `angle` | float | Line angle to x-axis (radians, [-π, π)) |
| `gradient_angle` | float | Angle to x-axis, same direction as gradient |
| `origin_x` | float | X-coordinate of closest point to origin |
| `origin_y` | float | Y-coordinate of closest point to origin |
| `direction_x` | float | X-component of line direction |
| `direction_y` | float | Y-component of line direction |
| `valid` | bool | True if normal is unit length |
| `empty` | bool | True if normal is zero |

### Methods

```python
# Tuple accessors
l.normal()           # -> (nx, ny)
l.direction()        # -> (dx, dy)
l.origin_point()     # -> (x, y)

# Point-to-line operations
l.distance(x, y)     # signed perpendicular distance
l.project(x, y)      # project point onto line -> (x, y)
l.normal_project(x, y)  # signed distance along normal

# Line evaluation
l.x_at(y)            # x-coordinate at given y
l.y_at(x)            # y-coordinate at given x

# Coordinate transforms
l.world2line(x, y)   # world -> line-local coords -> (along, across)
l.line2world(x, y)   # line-local -> world coords -> (wx, wy)

# Line-to-line operations
l.is_parallel(other)       # True if lines are parallel
l.intersection(other)      # -> (x, y) or None if parallel
l.angle_to(other)          # angle between lines (radians)

# Transformations (return new Line)
l.translated_ortho(dist)   # shift along normal
l.translated_to(x, y)      # translate to pass through point
l.rotated(angle)            # rotate around origin
l.rotated_around(angle, x, y)  # rotate around arbitrary point
l.scaled(s)                 # scale distance from origin
l.normal_flipped()          # flip normal direction

# In-place transformations
l.translate_ortho(dist)
l.translate_to(x, y)
l.rotate(angle)
l.scale(s)
l.normal_flip()

# Drawing
l.draw(image, color=[0,0,255], thickness=1, line_type=8,
       normal_length=0.0, tip_length=0.0)
```

## LineSegment

A `LineSegment` extends `Line` with start/end distances along the line
direction, defining a finite segment.

### Construction

```python
# Default (degenerate) segment
seg = geo.LineSegment()

# From normal, distance, and line extents
seg = geo.LineSegment(normal_x=0.0, normal_y=1.0, distance=5.0,
                      line_beg=-10.0, line_end=10.0, octave=0)

# From endpoint coordinates (most common)
seg = geo.LineSegment.from_endpoints(x1=10.0, y1=20.0,
                                     x2=90.0, y2=80.0, octave=0)
```

### Properties

Inherits all `Line` properties, plus:

| Property | Type | Description |
|----------|------|-------------|
| `start` | float | Start distance along line direction |
| `end` | float | End distance along line direction |
| `center_dist` | float | Center distance along line direction |
| `length` | float | Segment length |
| `octave` | int | Detection octave (scale level) |

### Methods

```python
# Endpoint access
seg.start_point()     # -> (x, y)
seg.end_point()       # -> (x, y)
seg.center_point()    # -> (x, y)
seg.end_points()      # -> (x1, y1, x2, y2)

# Range checks
seg.in_range(dist)         # True if dist is within [start, end]
seg.in_range_point(x, y)   # True if point projects into segment
seg.in_range_tol(x, y, tol)  # ... with tolerance

# Clipping
seg.trim_to_box(max_x, max_y, min_x=0, min_y=0)  # -> new segment, empty if none of it is inside

# Segment-to-segment
seg.check_overlap(other)  # True if segments overlap
seg.error(reference_line) # fitting error vs reference

# Transformations (return new LineSegment)
seg.translated(dist)              # shift along normal
seg.rotated(angle, pivot)         # rotate around pivot (distance along line)
seg.scaled(s)                     # scale around midpoint
seg.scaled_around(s, pivot)       # scale around pivot
seg.normal_flipped()              # flip normal
seg.endpoint_swapped()            # swap start/end

# Drawing (same as Line.draw)
seg.draw(image, color=[0,255,0], thickness=2)
```

## Polygon

A `Polygon` stores a list of vertices in line-local coordinates with a pivot
point.

```python
poly = geo.Polygon()
poly.add_vertex(0.0, 0.0)
poly.add_vertex(1.0, 0.0)
poly.add_vertex(1.0, 1.0)

print(poly.size)         # 3
print(poly.is_convex)    # True
print(poly.vertices)     # [(0, 0), (1, 0), (1, 1)]

# World-space vertices
world_verts = poly.world_vertices()  # list[(x, y)]

# Drawing
img = np.zeros((100, 100, 3), dtype=np.uint8)
poly.draw(img, color=[255, 0, 0])
poly.fill(img, color=[0, 0, 255])
```

## Drawing Utilities

Render line segments onto images — useful for visualization and debugging:

```python
import le_geometry as geo

segments = [
    geo.LineSegment.from_endpoints(10, 20, 90, 20),
    geo.LineSegment.from_endpoints(50, 10, 50, 90),
]

img = np.zeros((100, 100, 3), dtype=np.uint8)

# Uniform color (returns new image)
result = geo.draw_lines(img, segments, color=[0, 255, 0])

# Random colors per segment
result = geo.draw_lines_random(img, segments)

# With string labels
labels = ["horizontal", "vertical"]
result = geo.draw_lines_labeled(img, segments, labels)

# In-place variants (modify img directly)
geo.draw_lines_inplace(img, segments, color=[255, 0, 0])
geo.draw_lines_random_inplace(img, segments)
```

### Trim Line to Bounding Box

Convert an infinite `Line` into a `LineSegment` clipped to an image:

```python
line = geo.Line(0.0, 1.0, 50.0)
seg = geo.trim_to_box(line, max_x=640, max_y=480)
print(seg.start_point(), seg.end_point())
```

## LineOptimizer

Refine line segment positions against a gradient magnitude image using
a box-constrained L-BFGS-B solver:

```python
import le_geometry as geo
import numpy as np

# Create gradient magnitude (e.g. from le_imgproc)
mag = np.zeros((100, 100), dtype=np.float32)
mag[50, :] = 1.0   # strong horizontal edge at row 50

# Initial estimate (slightly off)
seg = geo.LineSegment.from_endpoints(10.0, 48.0, 90.0, 48.0)

# Optimize single segment (returns mean gradient magnitude along it, distance, rotation)
mean_mag, d, r = geo.optimize_line_segment(mag, seg)
print(f"Mean magnitude: {mean_mag:.4f}, shift: {d:.2f}, rotation: {r:.4f}")

# In-place optimization (modifies seg, returns the mean magnitude)
mean_mag = geo.optimize_line_segment_inplace(mag, seg)

# Batch optimization
segments = [seg, geo.LineSegment.from_endpoints(20.0, 49.0, 80.0, 49.0)]
optimized, mean_mags = geo.optimize_line_segments(mag, segments)
for s, m in zip(optimized, mean_mags):
    print(f"  {s}, mean magnitude={m:.4f}")
```

## Line Profile

`line_profile` gives the mean and the standard deviation of an image along a
segment, shifted sideways by each of a list of offsets:

```python
import le_geometry as geo
import numpy as np

# every pixel holds its column
image = np.tile(np.arange(60, dtype=np.uint8), (50, 1))
seg = geo.LineSegment.from_endpoints(20.0, 10.0, 20.0, 40.0)
print(seg.normal_x, seg.normal_y)  # -1.0 0.0

mean, std = geo.line_profile(image, seg, [-2.0, 0.0, 2.0, 100.0])
print(mean)  # [22. 20. 18. nan]
print(std)   # [ 0.  0.  0. nan]
```

A positive offset moves the segment in the direction of its normal
(`normal_x`, `normal_y`), a negative one against it. Each shifted segment is
sampled every `step` pixels (default 1), as `lsfm::Mean` does, with the
`interpolation` `"nearest"`, `"nearest_round"`, `"bilinear"` (default) or
`"bicubic"`, and the deviation is that of the samples themselves (divided
by their number). Only the part of a line inside the image has samples; where
there is none, and for a segment without a direction, both entries are NaN. A
step that would take more than ten million samples raises a `ValueError`.

The image has one channel of `uint8`, `int8`, `uint16`, `int16`, `int32`,
`float32` or `float64` and is contiguous, so every layer of a detector's
`image_data()` can be passed as it is. Both results are new `float64` arrays
with one entry per offset. Python's global lock is released while sampling.
Use `line_profile_f64` for a `LineSegment_f64`.

## Line Samples

`line_samples` gives the values themselves, at positions along a segment and
offsets across it:

```python
# every pixel holds its column; a segment along the columns
seg = geo.LineSegment.from_endpoints(10.0, 25.0, 40.0, 25.0)
values = geo.line_samples(image, seg, [0.0, 2.5, 30.0], [0.0, 1.0])
print(values.shape)  # (2, 3): offsets, positions
print(values[0])     # [10.  12.5 40. ]
```

A position is a distance in pixels from the segment's start point toward its
end point, an offset one along its normal; both may lie beyond the segment. The
`interpolation` is one of the four of `line_profile`. A value is NaN where the
interpolation cannot read the image (the bounds are those of `lsfm::Mean`), and
everywhere for a segment without a direction. The image types are those of
`line_profile`. The result is a new `float64` array; more than ten million
values raise a `ValueError`. It releases the interpreter lock while it works.
Use `line_samples_f64` for a `LineSegment_f64`.

## Visualization Helpers

```python
import le_geometry as geo

# Color-code an NMS edge map
nms_map = np.zeros((100, 100), dtype=np.int8)
color_img = geo.create_nms_color(nms_map)

# Add border padding to an image
bordered = geo.apply_border(img, border=10)

# Save matrix as normalized grayscale PNG
geo.save_normalized(matrix, "output")  # writes output.png

# Save edge map as colored PNG
geo.save_edge(edge_map, "edges")  # writes edges.png

# Generate a random BGR+A color
r, g, b, a = geo.random_color()
```

## 3D Geometry

### Line3

An infinite 3D line represented by a point and a unit direction vector.

```python
# From a point and a direction, or through two points
l = geo.Line3(px=0, py=0, pz=0, vx=1, vy=0, vz=0)
l2 = geo.Line3.two_point(bx=0, by=1, bz=0, ex=0, ey=1, ez=2)

# Properties
l.origin        # -> (x, y, z)
l.direction     # -> (vx, vy, vz), of unit length
l.momentum      # -> Pluecker momentum (x, y, z)
l.cayley        # -> (w, s0, s1, s2); geo.Line3.from_cayley builds the line again
l.valid()       # True if the direction has unit length
l.empty()       # True if the direction is zero

# Distances and points
l.distance_to_point(x=1, y=2, z=3)  # shortest distance from the point
l.distance_to_line(l2)              # shortest distance between the lines
l.nearest_point(x=1, y=2, z=3)      # -> (x, y, z) on the line
l.nearest_point_to_line(l2)         # -> (x, y, z) on l, nearest to l2
l.normal_distance(x=1, y=2, z=3)    # how far along the line that point lies
l.distance_origin(2.0)              # -> (x, y, z) at this distance along the line
l.angle_to(l2)                      # radians

# Changes, all in place
l.flip()
l.translate(tx=0, ty=1, tz=0)
l.rotate(rx=0, ry=0, rz=1.57)       # a Rodrigues vector, around the origin
```

### LineSegment3

A finite 3D line segment. It extends `Line3`, so it has its members too.

```python
seg = geo.LineSegment3.from_endpoints(x1=0, y1=0, z1=5, x2=10, y2=0, z2=5)

# Endpoints
seg.start_point()   # -> (x, y, z)
seg.end_point()     # -> (x, y, z)
seg.center_point()  # -> (x, y, z)
seg.length          # segment length

# Against another line
seg.nearest_point_on_segment(l)  # -> (x, y, z), kept between the endpoints
seg.error(l)                     # sum of the squared endpoint distances

# Changes, in place
seg.flip()
seg.endpoint_swap()
```

### Plane

A 3D plane given by a point and a normal vector.

```python
plane = geo.Plane(px=0, py=0, pz=0, nx=0, ny=0, nz=1)
other = geo.Plane.from_three_points(
    x1=0, y1=0, z1=0, x2=1, y2=0, z2=0, x3=0, y3=0, z3=1
)

# Properties
plane.normal          # -> (nx, ny, nz), of unit length
plane.dist_to_origin  # signed distance of the plane from the origin
plane.valid()         # True if the normal has unit length
plane.empty()         # True if the normal is zero

# Points, lines and planes
plane.distance(x=1, y=2, z=3)       # signed distance to the point
plane.nearest_point(x=1, y=2, z=3)  # -> (x, y, z) on the plane
plane.intersects_line(seg)          # False for a parallel line
plane.intersection_with_line(seg)   # -> (x, y, z) or None
plane.intersection_with_plane(other)  # -> Line3 or None
plane.angle_to_plane(other)         # radians

# Changes, in place
plane.translate(tx=0, ty=0, tz=1)
plane.translate_ortho(1.0)  # along the normal
plane.flip()
```

### Pose

A 6-DOF rigid-body transformation (translation + rotation).

```python
pose = geo.Pose(tx=0, ty=0, tz=1, rx=0, ry=0, rz=0)

# Properties
pose.origin       # -> (tx, ty, tz)
pose.orientation  # -> (rx, ry, rz), a Rodrigues vector

# Matrices, as lists of rows
pose.rot_matrix()     # 3x3 rotation
pose.hom_matrix()     # 4x4 pose to world
pose.base_h_matrix()  # 4x4 world to pose

# Changes, in place
pose.translate(tx=0, ty=0, tz=1)
pose.rotate(rx=0, ry=0.1, rz=0)
pose.concat(geo.Pose(tx=1))  # chains another pose
```

### Camera Classes

Camera models extend `Pose` with intrinsic parameters. A camera is built from
its values, or from a `Camera`.

```python
# Pinhole camera: intrinsics and pose alone
cam = geo.Camera(focal_x=500, focal_y=500, offset_x=320, offset_y=240,
                 width=640, height=480)
cam.focal       # -> (fx, fy)
cam.offset      # -> (cx, cy)
cam.image_size  # -> (width, height)

# The projecting classes take a 3D point
u, v = geo.CameraHom(cam).project_point(1.0, 2.0, 10.0)

# CameraPluecker, Camera2P and CameraCV project 3D lines too
line3d = geo.Line3(px=0, py=1, pz=10, vx=1, vy=0, vz=0)
segment3d = geo.LineSegment3.from_endpoints(x1=-1, y1=1, z1=10, x2=1, y2=1, z2=10)

cam_p = geo.CameraPluecker(cam)
line2d = cam_p.project_line(line3d)
segment2d = cam_p.project_line_segment(segment3d)

# Camera2P: projects a 3D line through two of its points
line2d = geo.Camera2P(cam).project_line(line3d)

# CameraCV: projection through OpenCV, no distortion
u, v = geo.CameraCV(cam).project_point(1.0, 2.0, 10.0)
```

### Rays of Pixels

`points_from_pixels(camera, pixels)` takes pixels of shape `(n, 2)` and returns
their world points on the camera's image plane, shape `(n, 3)`. A point minus
`camera.origin` is the direction of the pixel's viewing ray.
`points_from_pixels_f64` takes a `Camera_f64`.

## Precision Presets

Each class is available in single and double precision:

| Default (float) | Double precision | Description |
|------------------|------------------|-------------|
| `Line` | `Line_f64` | Infinite 2D line |
| `LineSegment` | `LineSegment_f64` | Finite 2D segment |
| `Polygon` | `Polygon_f64` | 2D polygon |
| `Line3` | `Line3_f64` | Infinite 3D line |
| `LineSegment3` | `LineSegment3_f64` | Finite 3D segment |
| `Plane` | `Plane_f64` | 3D plane |
| `Pose` | `Pose_f64` | Camera pose |
| `Camera` | `Camera_f64` | Pinhole camera |
| `CameraHom` | `CameraHom_f64` | Homogeneous camera |
| `CameraPluecker` | `CameraPluecker_f64` | Pluecker camera |
| `Camera2P` | `Camera2P_f64` | 2-point camera |
| `CameraCV` | `CameraCV_f64` | OpenCV camera |
| `draw_lines` | `draw_lines_f64` | Drawing (f64 segments) |
| `trim_to_box` | `trim_to_box_f64` | Clipping (f64 line) |
| `optimize_line_segment` | `optimize_line_segment_f64` | Optimizer (f64) |
| `line_profile` | `line_profile_f64` | Line profile (f64 segment) |
| `line_samples` | `line_samples_f64` | Line samples (f64 segment) |

## Build & Test

```bash
# Build the module
bazel build //libs/geometry/python:le_geometry

# Run tests
bazel test //libs/geometry/python:test_le_geometry

# Run all geometry library tests (C++ and Python)
bazel test //libs/geometry/...
```

## Architecture

```
python/
├── src/
│   ├── geometry_binding.hpp     # Binding declarations
│   ├── geometry_binding.cpp     # 2D geometry/draw/optimizer/profile/sample bindings
│   ├── geometry3d_binding.cpp   # 3D geometry bindings (Line3, cameras, etc.)
│   └── module_le_geometry.cpp   # PYBIND11_MODULE entry
├── tests/
│   └── test_le_geometry.py      # Python integration tests
├── BUILD.bazel
└── README.md
```

### Module Dependency Graph

```
le_geometry  (standalone — no Python imports)
    │
    └── Provides Line, LineSegment, Polygon, drawing, optimizer, line profile and samples
```

`le_geometry` is a root module with no Python-level imports.
`le_lsd` imports it and re-exports `Line`/`LineSegment` for convenience.

## See Also

- [le_imgproc](../../imgproc/python/README.md) — gradient filters (input for LineOptimizer)
- [le_lsd](../../lsd/python/README.md) — line segment detection (uses Line/LineSegment)
- [le_eval](../../eval/python/README.md) — performance benchmarking
- [le_edge](../../edge/python/README.md) — edge detection
