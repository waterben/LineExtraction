# le_lsd — Python Bindings for Line Segment Detection Library

Python bindings for the `libs/lsd` C++ library using [pybind11](https://pybind11.readthedocs.io/).

## Overview

This module provides a comprehensive collection of line segment detection
algorithms with a unified interface:

- **7 detector implementations** — CC, CP, Burns, FBW, EL, EP, HoughP
- **17 more in double precision** — ED, ES, Hough and fourteen `LsdEL` variants
- **2 more in `le_lsd_contrib`** — FGioi and EDLines wrap third-party code
  that is not MIT licensed (the AGPL-3.0 LSD, EDLines) and are in that
  separate module, `//libs/lsd/python:le_lsd_contrib`
- **1 more in `le_lsd_susan`** — `LsdEL` with the SUSAN gradient, whose code is
  for research use only, in a module of its own,
  `//libs/lsd/python:le_lsd_susan`
- **Unified API** — all detectors share `.detect()`, `.line_segments()`, `.lines()`
- **Runtime tuning** — parameter access via `ValueManager` interface
- **Auxiliary data** — gradient maps, edge maps, segment labels
- **Dual precision** — float (default) and double (`_f64` suffix)

Images are passed as NumPy arrays and automatically converted to/from `cv::Mat`.

> **NumPy requirements and `cv2` interoperability:** Arrays must be writable and C-contiguous. For details and examples see the [le_imgproc README](../../imgproc/python/README.md#numpy-array-requirements).

> **Dependencies:** `le_lsd` imports `le_geometry`, `le_imgproc`, and `le_edge`
> at load time.  All three modules must be available.

> **Backward compatibility:** `le_lsd.Line` and `le_lsd.LineSegment` are
> re-exported from `le_geometry` — either import path works.

## Quick Start

```python
import numpy as np
import le_lsd

# Create a test image with a bright rectangle
img = np.zeros((100, 100), dtype=np.uint8)
img[30:70, 30:70] = 255

# Detect line segments
detector = le_lsd.LsdCC()
detector.detect(img)

# Access results
segments = detector.line_segments()  # list[LineSegment]
for seg in segments:
    sx, sy = seg.start_point()
    ex, ey = seg.end_point()
    print(f"({sx:.0f},{sy:.0f}) -> ({ex:.0f},{ey:.0f}), len={seg.length:.1f}")
```

## Available Detectors

| Class | Algorithm | Key Parameters |
|-------|-----------|----------------|
| `LsdCC` | Connected Components | `th_low`, `th_high`, `min_pix`, `max_gap`, `err_dist`, `flags` |
| `LsdCP` | Connected components with patterns | `th_low`, `th_high`, `min_pix`, `max_gap`, `err_dist`, `pat_tol`, `flags` |
| `LsdBurns` | Burns gradient regions | `th_low`, `th_high`, `min_pix`, `part_num`, `flags` |
| `LsdFBW` | Fast region growing | `th_low`, `th_high`, `min_pix`, `ang_th`, `flags` |
| `le_lsd_contrib.LsdFGioi` | LSD of Grompone von Gioi et al., AGPL-3.0 | `quant`, `ang_th`, `log_eps`, `density_th`, `n_bins` |
| `le_lsd_contrib.LsdEDLZ` | EDLines, third-party license | `gradient_threshold`, `anchor_threshold`, `min_line_len` |
| `LsdEL` | Edge Linking | `th_low`, `th_high`, `min_pix`, `dist`, `min_len`, `log_eps`, `flags` |
| `LsdEP` | Edge Pattern | `th_low`, `th_high`, `min_pix`, `dist`, `min_len`, `pat_tol`, `max_gap`, `mag_mul`, `mag_th`, `flags` |
| `LsdHoughP` | Probabilistic Hough | `th_low`, `th_high`, `vote_threshold`, `min_length`, `max_gap` |

All detectors are available in double precision with a `_f64` suffix (e.g.,
`LsdCC_f64`).

These exist in double precision only, take no constructor arguments, and have
their parameters set with `set_value` and its typed forms:

| Class | Algorithm |
|-------|-----------|
| `LsdED_f64` | `LsdEL` with edges drawn from anchor pixels (Edge Drawing) |
| `LsdES_f64` | `LsdEL` with edges linked by a simple search |
| `LsdHough_f64` | Segments along the lines of the standard Hough transform |

The fourteen `LsdEL` variants find the edges with something else than the
Sobel gradient. They are the types of `lsd/lsd_el_variants.hpp`:

| Class | Edges from |
|-------|------------|
| `LsdELQfstOdd_f64`, `LsdELSqOdd_f64`, `LsdELSqfOdd_f64`, `LsdELSqlgfOdd_f64` | extrema of the odd response of a quadrature filter |
| `LsdELQfstEven_f64`, `LsdELSqEven_f64`, `LsdELSqfEven_f64`, `LsdELSqlgfEven_f64` | zero crossings of the even response |
| `LsdELPclg_f64`, `LsdELPcsq_f64`, `LsdELPclsq_f64`, `LsdELPclsqf_f64` | phase congruency |
| `LsdELRmg_f64` | morphological gradient |
| `LsdELRcmg_f64` | morphological color gradient; takes three channels |

One more variant has its edges from the SUSAN gradient. It is not MIT licensed
(research use only, must not be sold), so it is in the module `le_lsd_susan`,
which is not linked with the AGPL code of `le_lsd_contrib`:

```python
import le_lsd_susan

det = le_lsd_susan.LsdELSusan_f64()  # an le_lsd.LsdBase_f64
det.detect(img)  # uint8 grayscale image
segments = det.line_segments()
```

Its `detect` refuses other arrays with `ValueError` and reads a copy of the
array, like the seventeen above, but keeps the interpreter lock.

The `detect` of all seventeen takes a non empty `uint8` array with one channel,
three for `LsdELRcmg_f64`, and raises `ValueError` for any other. It reads a
copy of the array and releases the interpreter lock.

`LsdELRmg_f64` and `LsdELRcmg_f64` take a `grad_mask_size` up to 15.
`LsdELRcmg_f64.detect` raises for a `grad_rejection` too high for a mask above 9;
see the [imgproc README](../../imgproc/README.md#rcmg-color-gradient).

## Unified Detector API

Every detector inherits from `LsdBase` and shares the same interface:

### Detection

```python
detector = le_lsd.LsdCC()
detector.detect(img)  # uint8 grayscale image
```

#### Threads

`detect` releases Python's global lock while the C++ detector runs, so other
Python threads keep working. Converting the image argument happens under the
lock. `image_data_by_name`, `image_data`, `segment_map` and `pattern_map`
release it while the C++ side computes; handing the result to NumPy happens
under the lock.

One detector serves one thread at a time, because nothing guards it. The
segments, lines and image layers it returned point into the detector's memory:
finish with them, or copy the numbers you need, before the next `detect`. Give
every thread its own detector, or coordinate the access yourself. Do not modify
the image array while `detect` reads it.

The detectors in `le_lsd_contrib` wrap third-party code that was not checked
for shared state, so their `detect` keeps the global lock, and so does that of
`le_lsd_susan.LsdELSusan_f64`. Call it on the
detector itself: `le_lsd.LsdBase.detect(det, img)` goes through the binding of
the base class, which releases the lock.

### Results

```python
# Detected line segments (most common)
segments = detector.line_segments()  # list[LineSegment]

# Infinite lines (without endpoint info)
lines = detector.lines()  # list[Line]

# Endpoint tuples
endpoints = detector.end_points()  # list of endpoint data

# All segments in one array, without a Python object per line
array = detector.line_segments_array()  # shape (n, 6)
x1, y1, x2, y2, normal_x, normal_y = array.T
```

`line_segments_array()` returns a new C-contiguous array with one row per
segment, in the order of `line_segments()`: `x1, y1, x2, y2, normal_x,
normal_y`. Its type is the detector's number type, `float32`, or `float64` for
the `_f64` detectors, and its shape is `(0, 6)` without lines. Unlike the
result of `line_segments()`, the array owns its numbers, so the next `detect`
does not change it. The normal is part of each row because the endpoints do not
give it: a line may run either way along its normal.

### Auxiliary Image Data

Each detector produces intermediate image data (gradient maps, edge maps,
segment label images, etc.) that can be inspected:

```python
# What data is available?
for entry in detector.image_data_descriptor():
    print(f"{entry.name}: {entry.description}")

# Get the data (list of numpy arrays)
data = detector.image_data()
for entry, mat in zip(detector.image_data_descriptor(), data):
    print(f"{entry.name}: shape={mat.shape}, dtype={mat.dtype}")
```

`image_data_by_name(name)` returns one layer and computes only that one, so
reading `"mag"` from `LsdEL`, `LsdEP` or `LsdHoughP` does not compute the
gradient direction `"dir"`. `image_data()` computes every layer. An unknown
name gives an empty array.

`LsdEL` with a quadrature filter, such as `LsdELQfstOdd_f64` or
`LsdELPclg_f64`, has the filter's responses as layers too: `"even"`, `"odd"`,
`"energy"` and `"phase"`, the latter `atan2(even, odd)` in radians.

### Segment and Pattern Maps

The edge linking and pattern detectors can say which pixel belongs to which
edge:

| Method | Detectors | Label |
|--------|-----------|-------|
| `segment_map()` | `LsdEL`, its variants (SUSAN's too), `LsdEP`, `LsdED_f64`, `LsdES_f64` | index of the edge segment |
| `pattern_map()` | `LsdEP`, `LsdCP` | index of the pattern, a part of an edge |

```python
det = le_lsd.LsdEP()
det.detect(img)
segments = det.segment_map()  # int32, shape of img
patterns = det.pattern_map()  # int32, shape of img
edge_pixels = segments >= 0
```

Each call returns a new `int32` image of the input's size, with -1 outside every
segment or pattern. Where two share a pixel, the higher index wins. Before the
first `detect` the array is empty. `LsdEP.pattern_map()` also labels patterns of
edges that were too short to become a segment.

These maps are not entries of `image_data_descriptor()`. The layer
`segment_map` of `LsdCC` and `LsdCP` is another image: its labels start at 1, and
0 and negative values mean that no segment covers the pixel.

### Parameter Configuration

All detectors inherit from `ValueManager`:

```python
detector = le_lsd.LsdCC()

# List all parameters
for name, val in detector.values().items():
    print(f"{name} = {val}")

# Modify parameters
detector.set_int("edge_min_pixels", 20)
detector.set_double("split_error_distance", 1.5)

# Read back
val = detector.get_value("edge_min_pixels")
print(val.get_int())
```

## Detector Examples

### LsdCC — Connected Components

The most versatile general-purpose detector:

```python
det = le_lsd.LsdCC()
det.detect(img)
segments = det.line_segments()

# With custom thresholds, as parts of the largest gradient (0 to 1)
det = le_lsd.LsdCC(th_low=0.01, th_high=0.03, min_pix=15, max_gap=3)
det.detect(img)
```

### LsdFGioi — LSD with a Contrario Validation

The LSD of Grompone von Gioi, Jakubowicz, Morel and Randall, named after its
first author. It wraps the AGPL-3.0 code and lives in `le_lsd_contrib`:

```python
import le_lsd_contrib

det = le_lsd_contrib.LsdFGioi(
    quant=3.0,
    ang_th=30.0,
    log_eps=1.0,
    density_th=0.5,
    n_bins=512,
)
det.detect(img)
segments = det.line_segments()
```

### LsdEDLZ — EDLines

Fast anchor-based detection, in `le_lsd_contrib`:

```python
det = le_lsd_contrib.LsdEDLZ(
    gradient_threshold=20,
    anchor_threshold=10,
    min_line_len=15,
)
det.detect(img)
```

### LsdBurns — Burns Gradient Regions

Classic gradient-based approach:

```python
det = le_lsd.LsdBurns(
    th_low=0.01, th_high=0.03,
    min_pix=10, part_num=5,
    flags=le_lsd.BURNS_NMS,
)
det.detect(img)
```

### LsdHoughP — Probabilistic Hough Transform

Wraps OpenCV's probabilistic Hough:

```python
det = le_lsd.LsdHoughP(
    th_low=0.05, th_high=0.15,
    vote_threshold=30,
    min_length=20,
    max_gap=5,
)
det.detect(img)
```

## Line / LineSegment

`le_lsd.Line` and `le_lsd.LineSegment` are re-exported from `le_geometry`.
Both import paths are equivalent:

```python
# These are the same type:
seg1 = le_lsd.LineSegment.from_endpoints(10, 20, 90, 80)
seg2 = le_geometry.LineSegment.from_endpoints(10, 20, 90, 80)

# Full Line/LineSegment API documented in le_geometry
```

See [le_geometry](../../geometry/python/README.md) for the complete
`Line` and `LineSegment` API reference.

## Contour Points to Line Segments

`fit_line_segments` fits segments to ordered contour points, without running a
detector on an image. It splits the points where they leave the line between the ends
of a part by more than `split_distance` pixels and fits a line to each part.

```python
import cv2
import numpy as np
import le_lsd

mask = np.zeros((100, 100), dtype=np.uint8)
mask[20:80, 30:70] = 255
contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)

segments = le_lsd.fit_line_segments(contours[0], split_distance=2.0, min_pixels=6, closed=True)
for seg in segments:
    print(seg.start_point(), seg.end_point())
```

The values shown are the defaults. The points are an `(N, 2)` or `(N, 1, 2)` array of
`int32`; fractions of other number types are cut off. A part with fewer than
`min_pixels` points gives no segment, so pass every pixel of a contour
(`CHAIN_APPROX_NONE`), not only its corners. With `closed=True` the last point is
joined to the first, and the contour is cut there and at the point farthest from the
first, so a side that runs through the first point comes out in two segments. Pass
`closed=False` for an open polyline. `fit_line_segments_f64` returns
`LineSegment_f64`.

## Line Graph

`LineGraphBuilder` finds where the segments of a detection meet and returns a
`LineGraph`: typed nodes with a sub-pixel position and a covariance, and one
directed edge per segment. Everything is read as NumPy arrays:

```python
det = le_lsd.LsdEL()
det.detect(img)
graph = le_lsd.LineGraphBuilder().build(det)

graph.node_positions      # (N, 2)
graph.node_covariances    # (N, 2, 2)
graph.node_types          # (N,), compare with int(le_lsd.LineNodeType.T)
graph.edge_nodes          # (M, 2), start and end node of segment i

# the validated junctions, as "these lines pass through this image point"
junctions = graph.constraints()
for j in range(len(junctions)):
    lines = junctions.lines[junctions.offsets[j]:junctions.offsets[j + 1]]
    print(junctions.positions[j], junctions.occlusions[j], lines)
```

Settings are the fields of `LineGraphOptions`. Double-precision detectors go with
`LineGraphBuilder_f64`. What the types and flags mean is described in the
[LSD library README](../README.md#3-line-graph).

## Flags & Constants

### CC Detector Flags

```python
le_lsd.CC_FIND_NEAR_COMPLEX  # 1 — find near complex structures
le_lsd.CC_CORNER_RULE         # 2 — apply corner detection rule
le_lsd.CC_ADD_THICK_PIXELS    # 4 — add thick pixel handling
```

### Burns Detector Flags

```python
le_lsd.BURNS_NMS  # 1 — enable non-maximum suppression
```

### FBW Detector Flags

```python
le_lsd.FBW_NMS    # 1 — enable non-maximum suppression
le_lsd.FBW_PATAN  # 2 — use the faster, less exact atan2
```

### Edge-Based Detector Flags

```python
le_lsd.EL_USE_NFA          # 1 — NFA-based validation (EL)
le_lsd.EL_USE_PRECISE_SPE  # 2 — precise sub-pixel estimation (EL)
le_lsd.EP_USE_PRECISE_SPE  # 2 — precise sub-pixel estimation (EP)
```

The two `USE_PRECISE_SPE` flags change nothing in these bindings: their detectors
estimate the support points with `PixelEstimator`, which gives whole pixels.

## Complete Pipeline Example

```python
"""Detect and visualize line segments on a test image."""
import numpy as np
import le_lsd
import le_lsd_contrib
import le_geometry as geo

# Create a synthetic test image
img = np.zeros((200, 200), dtype=np.uint8)
img[40:160, 40:160] = 200           # bright square
img[80:120, 80:120] = 50            # dark inner square

# Detect with multiple algorithms
detectors = {
    "CC": le_lsd.LsdCC(),
    "FGioi": le_lsd_contrib.LsdFGioi(),
    "Burns": le_lsd.LsdBurns(),
    "EDLines": le_lsd_contrib.LsdEDLZ(),
}

for name, det in detectors.items():
    det.detect(img)
    segs = det.line_segments()
    print(f"{name}: {len(segs)} segments")

    # Draw results
    vis = np.stack([img, img, img], axis=-1)  # grayscale -> BGR
    result = geo.draw_lines_random(vis, segs)

# Inspect image data from detector
det = le_lsd.LsdCC()
det.detect(img)
desc = det.image_data_descriptor()
data = det.image_data()
for entry, mat in zip(desc, data):
    print(f"  {entry.name}: {mat.shape} ({mat.dtype})")
```

## Double Precision

All detectors and types are available in double precision:

```python
det = le_lsd.LsdCC_f64()
det.detect(img)
segments = det.line_segments()   # list[LineSegment_f64]

for seg in segments:
    print(seg.length)   # float64 precision
```

## Build & Test

```bash
# Build the module
bazel build //libs/lsd/python:le_lsd

# Run tests
bazel test //libs/lsd/python:test_le_lsd

# Run all LSD library tests (C++ and Python)
bazel test //libs/lsd/...
```

## Architecture

```
python/
├── src/
│   ├── line_graph_binding.hpp # Line graph binding declaration
│   ├── line_graph_binding.cpp # Line graph, its options and constraints
│   ├── lsd_binding.hpp        # Binding declarations
│   ├── lsd_binding.cpp        # Detector + core type bindings
│   ├── module_le_lsd.cpp      # PYBIND11_MODULE entry
│   └── module_le_lsd_susan.cpp # le_lsd_susan entry, not MIT
├── tests/
│   ├── test_le_lsd.py         # Python integration tests
│   └── test_le_lsd_susan.py   # Tests of le_lsd_susan
├── BUILD.bazel
└── README.md
```

### Module Dependency Graph

```
le_imgproc ──► le_edge ──► le_lsd ◄── le_geometry
(ValueManager)  (NMS,ESD)   (detectors)   (Line, LineSegment)
```

`le_lsd` imports all three modules at load time:

- `le_geometry` — provides `Line`/`LineSegment` types (re-exported)
- `le_imgproc` — provides `ValueManager` base class
- `le_edge` — provides edge types used internally by some detectors

## See Also

- [le_geometry](../../geometry/python/README.md) — Line/LineSegment API, drawing, optimizer
- [le_edge](../../edge/python/README.md) — edge detection pipeline
- [le_imgproc](../../imgproc/python/README.md) — gradient filters and core types
- [le_eval](../../eval/python/README.md) — performance benchmarking
- [LSD demo](../../../examples/lsd/python/lsd_demo.py) — runnable example script
