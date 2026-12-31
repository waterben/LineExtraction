# Geometry Library

Geometric primitives and camera/stereo utilities used across LineExtraction. This library provides 2D/3D points, lines, planes, polygons, pose/camera models, and helpers for projections, triangulation, and visualization.

All types live in the `lsfm` namespace and are templated on the scalar type `FT` (typically `float` or `double`).

## Overview

```
lsfm::
  ├── Matx<FT,R,C>          Fixed-size matrix (Eigen-based)
  │   ├── Vec2<FT>           2D vector / point
  │   ├── Vec3<FT>           3D vector / point
  │   └── Vec4<FT>           Homogeneous vector
  │
  ├── Line<FT>               2D infinite line  (Hesse normal form: n·p = d)
  │   └── LineSegment<FT>    2D finite segment (start/end distances along direction)
  │
  ├── Line3<FT>              3D infinite line  (point + direction)
  │   └── LineSegment3<FT>   3D finite segment (start/end distances)
  │
  ├── Plane<FT>              3D plane (Hesse normal form: n·x = d)
  ├── Polygon<FT>            2D polygon with pivot point
  │
  ├── Pose<FT>               6-DOF pose (translation + Rodrigues rotation)
  │   └── Camera<FT>         Pinhole camera (intrinsics + extrinsics)
  │       ├── CameraHom<FT>  Cached 3×4 projection matrix
  │       │   ├── CameraPluecker<FT>  + Plücker line projection
  │       │   ├── Camera2P<FT>        + two-point line projection
  │       │   └── CameraCV<FT>        OpenCV-backed projection (no distortion)
  │
  ├── Stereo<FT>             Ray-intersection triangulation
  │   └── StereoPlane<FT>    Interpretation-plane triangulation
  ├── StereoCV<FT>           OpenCV-backed triangulation
  │
  ├── LineOptimizer           Gradient-based line refinement (L-BFGS-B)
  └── Drawing utilities       text(), line(), quiver(), matches, polygons
```

## 2D Primitives

### Line (infinite)

Represents a 2D line in **Hesse normal form**: $\vec{n} \cdot \vec{p} = d$

```
       normal (nx, ny)
          ↑
    ──────┼──── line direction
          │
     d ←──┤ (signed distance from origin)
          O
```

```cpp
#include <geometry/line.hpp>

// From normal angle (rad) and distance to the origin
lsfm::Line2d line(M_PI / 4, 10.0);  // 45° at distance 10

// Through two points
lsfm::Line2d through(lsfm::Vec2d(0, 0), lsfm::Vec2d(1, 1));

// Properties
const lsfm::Vec2d point(3, 4);
double angle = line.angle();             // direction angle (rad)
double dist  = line.distance(point);     // signed distance to the point
double along = line.project(point);      // position of the point along the line
auto closest = line.lineDistOrigin(along);  // closest point on the line
bool par     = line.isParallel(through);    // parallelism test
```

### LineSegment (finite)

Extends `Line` with start/end distances along the line's direction vector.

```
      startPoint            endPoint
          ●━━━━━━━━━━━━━━━━━━●
          |←── length() ────→|
          |                   |
     startDist           endDist     (measured along direction from origin)
```

```cpp
#include <geometry/line.hpp>

// From two endpoints
lsfm::LineSegment2d seg(lsfm::Vec2d(10, 20), lsfm::Vec2d(100, 80));

// Properties
auto start  = seg.startPoint();
auto end    = seg.endPoint();
auto center = seg.centerPoint();
double len  = seg.length();

// Clip to image bounds; false if no point of the segment is inside
bool inside = seg.trim2Box(640, 480);

// Distance of both endpoints to a ground truth line, and their sum
lsfm::LineSegment2d truth(lsfm::Vec2d(10, 21), lsfm::Vec2d(100, 81));
double start_dist = 0, end_dist = 0;
double error = seg.error(truth, start_dist, end_dist);
```

**Common type aliases:**

| Float (`float`) | Double (`double`) | Vector type |
|------------------|-------------------|-------------|
| `Line2f` | `Line2d` | `Line2Vector` |
| `LineSegment2f` | `LineSegment2d` | `LineSegment2Vector` |

## 3D Primitives

### Line3 & LineSegment3

3D lines in point-direction form with Plücker and Cayley representations.

```
  Plücker coordinates:            Cayley parameterization:
  L = (d, m)                      Compact 4-parameter form
  d = direction                   ideal for optimization
  m = origin × direction          (used in 3D reconstruction)
```

```cpp
#include <geometry/line3.hpp>

// From two points
auto line = lsfm::Line3d::twoPoint({0,0,0}, {1,1,1});

double dist = line.distance(point);               // point-to-line
double ldist = line.distance(other_line);          // line-to-line
auto nearest = line.nearestPointOnLine(point);     // closest point

// Plücker / Cayley conversions (for optimization)
auto cayley = line.cayley();
auto back = lsfm::Line3d::lineFromCayley(cayley);
```

### Plane

3D plane in Hesse normal form: $\vec{n} \cdot \vec{x} = d$

```cpp
#include <geometry/plane.hpp>

// From 3 points
lsfm::Planed plane(p1, p2, p3);

// Intersections
lsfm::Vec3d point;
plane.intersection(line3d, point);       // line-plane → point

lsfm::Line3d isect_line;
plane.intersection(other_plane, isect_line);  // plane-plane → line
```

### Polygon

2D polygon with vertices relative to a configurable pivot point.

```cpp
#include <geometry/polygon.hpp>

// From line segment intersections (convex hull of a region)
lsfm::Polygon<double> poly(segments, pivot);
poly.draw(image, color);     // outline
poly.fill(image, color);     // filled
bool convex = poly.isConvex();
```

## Camera & Stereo

### Pose

6-DOF pose: 3D translation + Rodrigues rotation vector.

```cpp
#include <geometry/pose.hpp>

lsfm::Posed pose(0.5, 0.0, 0.0, 0.0, 0.1, 0.0);  // translation, Rodrigues vector
lsfm::Posed other(0.0, 0.2, 0.0, 0.0, 0.0, 0.0);
auto R = pose.rotM();  // 3×3 rotation matrix
auto H = pose.homM();  // 4×4 homogeneous matrix
pose.concat(other);    // compose in place
```

### Camera Hierarchy

```
  Camera<FT>           Pinhole (intrinsics + extrinsics, no distortion)
    └── CameraHom<FT>       + cached 3×4 projection matrix (batch-efficient)
        ├── CameraPluecker<FT>  + projects 3D lines to 2D lines (Plücker)
        ├── Camera2P<FT>        + projects 3D lines via two projected points
        └── CameraCV<FT>        projection through cv::projectPoints (no distortion)

Lens distortion, calibration and PnP are not implemented yet.
```

```cpp
#include <geometry/camera.hpp>
#include <geometry/cameracv.hpp>

// From intrinsics: focal lengths, principal point, image size
lsfm::Camerad cam(500, 500, 320, 240, 640, 480);

// From the horizontal field of view (rad) and the image size
lsfm::Camerad wide(M_PI / 2, lsfm::Vec2d(640, 480));

// Projection
auto P   = cam.projM();  // 3×4 projection matrix
auto fov = cam.fov();    // horizontal and vertical field of view
```

### Stereo Triangulation

```
  Left Camera ──── baseline ──── Right Camera
       \                          /
        \   corresponding        /
         \  pixels / lines      /
          \      ╳             /   ← triangulated 3D point/line
           \   /              /
            \ /              /
```

```cpp
#include <geometry/stereo.hpp>
#include <geometry/stereocv.hpp>

// Two cameras side by side
lsfm::Camerad cam_left(500, 500, 320, 240, 640, 480);
lsfm::Camerad cam_right(500, 500, 320, 240, 640, 480, 0.1, 0, 0);

// Ray intersection (midpoint of closest approach)
lsfm::Stereod stereo(cam_left, cam_right);
lsfm::Vec2d pixel_left(330, 240), pixel_right(280, 240);
auto point3d = stereo.triangulate(pixel_left, pixel_right);

lsfm::LineSegment2d seg_left(lsfm::Vec2d(330, 140), lsfm::Vec2d(330, 340));
lsfm::LineSegment2d seg_right(lsfm::Vec2d(280, 140), lsfm::Vec2d(280, 340));
auto line3d = stereo.triangulate(seg_left, seg_right);

// Interpretation-plane method (for non-rectified cameras)
lsfm::StereoPlane<double> planes(cam_left, cam_right);
auto line3d_planes = planes.triangulate(seg_left, seg_right);
```

`StereoPlane` cuts the two viewing planes of a line, so it works for any two
poses. It returns an empty segment only where the planes do not cut: which
image lines leave the depth open depends on where the cameras are.

### Multiview Line Triangulation

`MultiviewStereo<FT>` (`geometry/multiview.hpp`) triangulates a line seen by two or
more cameras. Each 2D line and its camera center span a plane, and the 3D line is the
least-squares intersection of these planes.

All cameras are given in one world frame. A `Camera` is a pinhole camera with x to
the right, y down and z forward; its position is the camera center in the world and
its rotation turns camera coordinates into world coordinates. From OpenCV's
extrinsics `R`, `t` (`x_cam = R x_world + t`) that is the rotation `R^T` and the
position `-R^T t`. There is no lens distortion, so undistort the lines first.

```cpp
#include <geometry/multiview.hpp>

// focal length, principal point and image size, then position and rotation (Rodrigues vector)
const lsfm::Vec2d focal(500, 500), center(320, 240), size(640, 480);
const lsfm::Vec3d rotation(0, 0, 0);
const std::vector<lsfm::Camerad> cameras{
    lsfm::Camerad(focal, center, size, lsfm::Vec3d(0, 0, 0), rotation),
    lsfm::Camerad(focal, center, size, lsfm::Vec3d(1, 0, 0), rotation),
    lsfm::Camerad(focal, center, size, lsfm::Vec3d(0, 1, 0), rotation)};
const lsfm::MultiviewStereod stereo(cameras);

auto segment = [](double x1, double y1, double x2, double y2) {
    return lsfm::LineSegment2d(lsfm::Vec2d(x1, y1), lsfm::Vec2d(x2, y2));
};
// one 3D segment as each camera sees it: (camera index, segment in pixels)
const std::vector<std::pair<size_t, lsfm::LineSegment2d>> track{
    {0, segment(220, 140, 420, 340)},
    {1, segment(120, 140, 320, 340)},
    {2, segment(220, 40, 420, 240)}};

const auto segment3d = stereo.triangulate(track);  // ends at (-1, -1, 5) and (1, 1, 5)
if (!segment3d.empty()) {
    const auto start = segment3d.startPoint();
    const auto end = segment3d.endPoint();
}
```

A segment track gives a `LineSegment3` that covers the observed end points, projected
onto the line. A track of `Line2d` gives the infinite `Line3`, and
`triangulate(tracks, results)` takes many tracks at once. The result is empty for
fewer than two observations or an unknown camera index. It is not tested how well the
planes cross: for a line that lies in one plane with all camera centers, such as a
line parallel to the baseline of two cameras, the result is not empty and means
nothing. In Python the class is `le_geometry.MultiviewStereo` (`_f64`), with
`triangulate_line` and `triangulate_segment`.

## Visualization

The `draw.hpp` header provides rich OpenCV-based drawing utilities:

```cpp
#include <geometry/draw.hpp>

// Text at a position: text, color, font, scale
lsfm::text(image, position, "Hello", color, cv::FONT_HERSHEY_SIMPLEX, scale);

// Line segments, each in its own color, in place
lsfm::linesR(image, segments);

// A copy of the image with the segments and their indices
cv::Mat labeled = lsfm::drawLines<double>(image, segments);

// A copy with the gradient field as arrows
cv::Mat arrows = lsfm::quiver<float>(image, gx, gy);  // the type of gx and gy

// Both images side by side with the matched lines; a match has queryIdx and
// matchIdx, as lsfm::DescriptorMatch (lfd/FeatureFilter.hpp) does
cv::Mat matched = lsfm::drawMatches<double>(image_left, lines_left, image_right, lines_right, matches);
```

## Line Optimization

Refines line segment positions by maximizing gradient magnitude response over orthogonal shift and rotation within a box. `LineOptimizerOptions` selects the stop criterion (objective delta, relative to the objective, or gradient norm), its threshold, the iteration limit (200 by default), the method and the backend. The default backend is LBFGS++, which runs box-constrained L-BFGS-B. A build with `--//tools/bazel/features:cppoptlib=true` defines `LSFM_LINE_OPTIMIZER_CPPOPTLIB` and uses cppoptlib instead, which also runs BFGS and conjugate gradient, kept in the box by a sine transform of each parameter; `kLineOptimizerHasCppoptlib` says which build this is.

```
  Before:                       After:
  ─ ─ ─ ─ ● ─ ─ ─ ─ ─ ●       ━━━━━━●━━━━━━━━━━●
           (slightly off)              (snapped to gradient ridge)
```

```cpp
#include <geometry/line_optimizer.hpp>

// magnitude is the gradient magnitude, here CV_32F; returns the mean magnitude
// on the optimized segment
double mean = lsfm::LineOptimizer<float>::optimize_line(magnitude, segment);
```

## Utility Functions

| Header | Functions |
|--------|-----------|
| `base.hpp` | `rodrigues()` (rotation vector ↔ matrix), `composeHom()`, `decomposeHom()` |
| `point.hpp` | `set()`, `get()`, `getX()`, `getY()`, pixel access helpers |
| `eigen2cv.hpp` | Eigen ↔ OpenCV type conversions, rotation format conversions |
| `vision.hpp` | `decomposeProjectionMatrix()` |

## Dependencies

| Library | Used For |
|---------|----------|
| Eigen | Core linear algebra (all matrix/vector types) |
| OpenCV | Image I/O, drawing, calibration, `cv::projectPoints` |
| LBFGS++ | Line optimization (L-BFGS-B solver) |
| cppoptlib | Line optimization with BFGS, L-BFGS-B or CG; only with `--//tools/bazel/features:cppoptlib=true` |
| `libs/utility` | `ValueManager` base class |

## Build

```bash
# Build geometry library
bazel build //libs/geometry:lib_geometry

# Run all geometry tests (14 test suites)
bazel test //libs/geometry:all

# Build and run specific test
bazel test //libs/geometry:test_line
```

## Directory Structure

```
libs/geometry/
├── BUILD.bazel
├── README.md
├── include/geometry/
│   ├── base.hpp              # Matrix/vector types, Rodrigues
│   ├── point.hpp             # Pixel access, point conversions
│   ├── line.hpp              # 2D Line, LineSegment
│   ├── line3.hpp             # 3D Line3, LineSegment3
│   ├── plane.hpp             # 3D Plane
│   ├── polygon.hpp           # 2D Polygon
│   ├── pose.hpp              # 6-DOF Pose
│   ├── camera.hpp            # Camera hierarchy
│   ├── cameracv.hpp          # OpenCV-backed Camera
│   ├── stereo.hpp            # Stereo, StereoPlane
│   ├── stereocv.hpp          # OpenCV-backed Stereo
│   ├── vision.hpp            # Projection decomposition
│   ├── draw.hpp              # Drawing utilities
│   ├── eigen2cv.hpp          # Eigen/OpenCV conversions
│   └── line_optimizer.hpp    # Gradient-based line refinement
├── python/                   # Python bindings (le_geometry)
│   ├── README.md
│   ├── src/
│   └── tests/
└── tests/                    # 14 C++ test suites
```

## Related Libraries and Resources

- [lsd](../lsd/README.md) — Line Segment Detection algorithms
- [lfd](../lfd/README.md) — Line Feature Descriptors
- [edge](../edge/README.md) — Edge detection algorithms
- [imgproc](../imgproc/README.md) — Image processing and gradient computation
- [algorithm](../algorithm/README.md) — Post-processing, accuracy evaluation, parameter optimization
- [utility](../utility/README.md) — Core utilities
- [Geometry Examples](../../examples/geometry/README.md) — Demonstration programs
- [Python Bindings](python/README.md) — `le_geometry` Python module
- [Thesis Evaluations](../../evaluation/thesis/) — Precision evaluations using geometric primitives
- [Main README](../../README.md) — Project overview
