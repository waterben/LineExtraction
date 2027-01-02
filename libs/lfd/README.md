# Line Feature Detector (LFD) Library

Comprehensive feature descriptor and matching library for line and point features with support for multiple visual tasks including stereo matching, motion estimation, and descriptor computation.

## Overview

How the descriptors and the graph matching work: [line descriptors](../../docs/concepts/line-descriptors.md)
and [line graph](../../docs/concepts/line-graph.md).

The `lfd` library provides a unified framework for:

- **Line feature descriptors**: LBD (Line Band Descriptor), LR (Left-Right), generic descriptors
- **Feature matching**: Line and point feature matching across images
- **Stereo vision**: Line and point matching for stereo pairs
- **Motion estimation**: Feature matching for motion/optical flow
- **Filtering**: Geometric and optical flow constraints for feature validation

## Related Libraries and Resources

- [lsd](../lsd/README.md) - Line Segment Detection algorithms
- [geometry](../geometry/README.md) - Geometric primitives and transformations
- [imgproc](../imgproc/README.md) - Image processing and feature extraction
- [eval](../eval/README.md) - Evaluation framework
- [LFD Examples](../../examples/lfd/README.md) - Demonstration programs
- [Main README](../../README.md) - Project overview

## Key Components

### Feature Descriptors

#### Line-Based Descriptors

**LBD (Line Band Descriptor)** (`FeatureDescriptorLBD.hpp`):

- SIFT-like descriptor for line features
- Multiple band configurations
- Rotation normalization support
- Template-based for flexible types
- Its header alone is the target `//libs/lfd:lib_lfd_lbd`, which links no detector

**Line Graph Descriptor** (`LineGraphDescriptor.hpp`):

- Describes a segment by the segments around it: in which direction and at
  which distance they lie, and how they are turned against it
- Tells apart segments that look alike, such as the edges of a facade
- Unchanged by rotation and translation, not by scale
- One `CV_32F` row per segment, 192 elements by default, compared by the
  Euclidean distance

**LR Descriptor** (`LRDescriptor.hpp`):

- Left-Right symmetric descriptor. `pos` of `FdcGenericLR` is the offset of the first
  band from the line on either side, 2 pixels by default
- For line matching verification
- Reduced computational cost
- Good for stereo validation

**Generic Descriptors** (`GenericDescriptor.hpp`):

- `FdcGeneric` samples bands along a segment and stores, per band, the sum of
  what a helper reads and the root of its variance, both scaled by the number of
  samples in all bands together: with one band the mean and the deviation
- `GchImgInterpolate` reads the image, `GchGradInterpolate` its gradient split
  by sign and turned to the segment, `GchGradImgInterpolate` both
- The helper's interpolator decides how a position between pixels is read
- With the LR descriptor it is the target `//libs/lfd:lib_lfd_lr`, which links no detector

#### Point Feature Descriptors

**Feature Descriptors** (`FeatureDescriptor.hpp`):

- Standard point feature descriptors
- Compatible with keypoint detectors
- OpenCV integration

### Feature Matching

#### Line Matching

**Line Graph Matcher** (`LineGraphMatcher.hpp`):

- Matches the segments of two [line graphs](../lsd/README.md) by an appearance
  descriptor such as LBD and by the segments around each segment
- Holds up where many segments look alike
- Takes matched points of the two images, from any point matcher, as fixed
  neighbors: on photos of scenes with depth the average precision then rises from
  0.48 to 0.63 ([points](../../docs/results/line-graph.md#points-from-a-point-matcher))
- Matches the junctions of the two graphs whose segments are matched
- Needs a similar scale and a moderately different view in the two images
- On photos the average precision rises from 0.37 with LBD alone to 0.63 for flat
  scenes and from 0.25 to 0.48 for scenes with depth ([line graph report](../../docs/results/line-graph.md#matching))

**Line Matching** (`lineMatching.hpp`), free functions around OpenCV's binary LBD descriptor:

```cpp
// The best match of each line, if its distance is small enough. The mask is optional: a row for each line of
// the first image, a column for each line of the second one, and 0 excludes the pair.
std::vector<cv::DMatch> matches = lsfm::lineMatchingLsdAndCV(img0, img1, lines0, lines1, mask);

// Only the matches that both directions agree on
std::vector<cv::DMatch> checked = lsfm::matchingLRcheck(img0, img1, lines0, lines1);
```

**Pairwise Line Matcher** (`PairwiseLineMatcher.hpp`):

- Implements the graph matching of L. Zhang and R. Koch, "An efficient and robust
  line segment matching approach based on LBD descriptor and pairwise geometric
  consistency", JVCIR 24(7), 2013, with the spectral technique of M. Leordeanu
  and M. Hebert, ICCV 2005
- Takes a list of candidate pairs and returns the largest group of them that is
  consistent, each line at most once
- Compares the angle, the crossing point and the distances of two lines of one
  image with the ones of their matches in the other image, so the images may be
  shifted, turned and scaled against each other. A match must also lie on the same
  side of the others in both images. Closer than 2 pixels to a line has no side,
  and beyond the ends of a line that tolerance grows by 2 pixels per two lengths
  of the line, because a small error of its direction moves its extension further
- Drops candidates with a descriptor distance above 0.35
- Needs at least two candidates that agree; time and memory grow with the square
  of the number of candidates, so filter them first

**Feature Matcher** (`FeatureMatcher.hpp`):

- Generic matcher for any feature type
- Configurable distance metrics
- Match filtering and validation

#### Point Matching

**Point Matchers** (Various):

- Stereo point matching
- Motion point matching
- Pairwise matching strategies

### Filtering & Constraints

#### Line Filtering

**Stereo Line Filter** (`StereoLineFilter.hpp`):

- Header only, in the target `//libs/lfd:lib_lfd_filters` with the motion filter,
  which `lib_gpu` uses without the detectors
- Epipolar constraint validation
- Stereo line compatibility checking
- Disparity consistency

**Motion Line Filter** (`MotionLineFilter.hpp`):

- Moves the lines of the previous frame by the expected movement and pairs them
  with the new lines nearby: the image is divided into 12 by 12 cells, and a
  pair needs lines in the same or in neighboring cells
- Takes lines that leave the image, before or after the movement: up to one cell
  outside, a line counts in the cells at the border; farther outside it has no
  pairs
- Rejects a pair whose angles differ by more than `angleTh` degrees, measured
  around the circle
- Rejects a pair whose start points and end points are both more than
  `maxPixelDist` pixels apart; one near end is enough, because a detector often
  finds only a part of a line. 0 sets no limit beyond the cells

**Global Rotation Filter** (`GlobalRotationFilter.hpp`):

- Estimates the rotation between two images from the directions and lengths of
  all lines, by the direction histograms of the same paper, with bins of 10
  degrees
- Uses the rotation only if the histograms of both images are similar after it.
  Every other rotation that fits nearly as well, as with the right angles of
  buildings, is kept as possible too
- Rejects a pair whose angle is more than 15 degrees off every possible rotation
- Rejects a pair whose lines differ in length by more than 4 times the shorter
  one, and every line without a length

#### Point Filtering

**Stereo Point Filter** (`StereoPointFilter.hpp`):

- Epipolar constraint for points
- Stereo consistency

**Motion Point Filter** (`MotionPointFilter.hpp`):

- Moves the points of the previous frame by the expected movement and pairs them
  with the new points in the same or in neighboring cells, by the same 12 by 12
  cells and the same rule for the border as the motion line filter

### Feature Tools

**Feature Tools** (`FeatureTools.hpp`):

- Utility functions for feature processing
- Descriptor computation helpers
- Match analysis and statistics

**Feature Filter Base** (`FeatureFilter.hpp`):

- Abstract filter interface
- Common filtering operations

### Matcher Implementations

**Stereo Matchers** (`StereoLineMatcher.hpp`, `StereoPointMatcher.hpp`):

```cpp
class StereoLineMatcher {
  // Match lines between stereo pairs
  // Enforces epipolar constraints
  // Returns validated correspondences
};
```

Both line matchers are in the target `//libs/lfd:lib_lfd_matchers` too, header only,
for programs that need no detector. `SwitchedStereoLineMatcher` and
`SwitchedMotionLineMatcher` of [`lib_gpu`](../gpu/README.md#the-switched-line-matchers)
give their matches on the CPU or on a CUDA device.

`distTh` is the largest descriptor distance of a match. With 0, the default, the
line matcher sets no limit and the point matcher takes twice the mean distance of
the best matches. The scale of the distances depends on the descriptor.

**Motion Matchers** (`MotionLineMatcher.hpp`, `MotionPointMatcher.hpp`):

```cpp
class MotionLineMatcher {
  // Match lines in sequential frames
  // Enforces motion consistency
  // Supports optical flow constraints
};
```

`distTh` is the largest distance in pixels between a line or point and its
predecessor after the expected movement, 1000 by default, 0 for no limit. The
line matcher hands it to its filter as `maxPixelDist`. A value near the error of
the expected movement drops many wrong matches.

**Motion Descriptors** (`MotionDescriptor.hpp`):

- Temporal feature descriptors
- Motion-aware matching
- Sequence analysis support

## Architecture

### Design Patterns

1. **Template-Based Architecture**
   - Flexible type support (float, double)
   - Compile-time specialization
   - Header-only implementation

2. **Matcher Interface**
   - Unified matching framework
   - Pluggable filters and constraints
   - Configurable via OptionManager

3. **Descriptor Framework**
   - Generic descriptor representation
   - Multiple distance metrics
   - Efficient comparison

### Class Hierarchy

The descriptor creators, and the matchers and filters for lines, as the headers define them.
Most of them also derive from `OptionManager`.

```
Fdc (descriptor creator for a set of lines)
  ├─ FdcLBD (line band descriptor)
  ├─ FdcGeneric (samples beside and along the line)
  └─ FdcGenericLR (left and right side on their own)

FdcObj
  ├─ FdcMotion (motion)
  └─ FdcOpenCVLBD (OpenCV's binary LBD)

Matchers, with no common base
  ├─ FmBruteForce (by descriptor distance)
  ├─ StereoLineMatcher (rectified stereo pairs)
  ├─ MotionLineMatcher (consecutive frames)
  ├─ PairwiseLineMatcher (pairwise geometric consistency)
  └─ LineGraphMatcher (segments and junctions of two line graphs)

FeatureFilter
  ├─ StereoLineFilter (stereo constraints)
  ├─ MotionLineFilter (motion constraints)
  └─ GlobalRotationFilter (one rotation for the whole image)
```

## Usage Examples

### Basic Line Matching

LBD descriptors, brute-force matching gated by a global rotation filter, then
pairwise geometric consistency (see `examples/lfd/src/match_test.cpp`):

```cpp
#include <lfd/FeatureDescriptorLBD.hpp>
#include <lfd/GlobalRotationFilter.hpp>
#include <lfd/PairwiseLineMatcher.hpp>
#include <lsd/lsd_cc.hpp>

using namespace lsfm;  // for brevity

using Seg = LsdCC<float>::LineSegment;
using Interp = FastRoundNearestInterpolator<float, short>;

FdcLBD<float, Seg, short, Interp> fdc1(gx1, gy1), fdc2(gx2, gy2);  // gradient images
std::vector<FdLBD<float>> lbd1, lbd2;
const std::vector<Seg>& lines1 = lsd1.lineSegments();  // lsd1, lsd2: detectors run on the images
const std::vector<Seg>& lines2 = lsd2.lineSegments();
fdc1.createList(lines1, lbd1);
fdc2.createList(lines2, lbd2);

GlobalRotationFilter<float, LsdCC<float>::LineSegmentVector> rf;
rf.train(lines1, lines2);

std::vector<DescriptorMatch<float>> candidates, matches;
FmBruteForce<float, FdLBD<float>> bf;
bf.train(lbd1, lbd2, rf);
bf.match(lbd1, lbd2, rf, candidates);

PairwiseLineMatcher<float, FdLBD<float>> pairwise;
pairwise.match1D(lines1, lines2, lbd1, lbd2, candidates, matches);
```

### Describing Segments by Their Neighbors

The [line graph](../lsd/README.md) gives every segment its direction, so that
its brighter side is always on the same hand. The neighbors of a segment are
the segments of at least `min_length` pixels with a midpoint within `radius`
pixels, whether or not they meet it. A segment without neighbors gets a zero
row.

```cpp
#include <lfd/LineGraphDescriptor.hpp>
#include <lsd/lsd_cc.hpp>

lsfm::LsdCC<float> det;
det.detect(img);
const lsfm::LineGraph<float> graph = lsfm::LineGraphBuilder<float>().build(det);

lsfm::LineGraphDescriptorOptions<float> options;
options.radius = 100.F;  // the default
const lsfm::LineGraphDescriptor<float> descriptor(options);
const cv::Mat rows = descriptor.compute(det.lineSegments(), graph);  // one row per segment
```

### Matching Line Graphs

Each segment keeps the `candidates` nearest segments of the other image. A
candidate then gains support from the neighbors that have a candidate fitting
the same turn and the same offset. Pairs that are each other's best are
matches. Two junctions are matched when at least `min_common` of their segments
are matched.

`directedSegments` turns each segment the way its graph edge runs, so that LBD
is computed the same way in both images. Use its result for the descriptor
only: the matcher takes the segments the graph was built from.

```cpp
#include <lfd/FeatureDescriptorLBD.hpp>
#include <lfd/LineGraphMatcher.hpp>
#include <lsd/lsd_el.hpp>

struct View {
  std::vector<lsfm::LineSegment<float>> segments{};
  lsfm::LineGraph<float> graph{};
  cv::Mat lbd{};  // one row per segment
};

View describe(const cv::Mat& img) {
  lsfm::LsdEL<float> det;
  det.detect(img);
  View view;
  view.segments = det.lineSegments();
  view.graph = lsfm::LineGraphBuilder<float>().build(det);

  cv::Mat gray, gx, gy;
  img.convertTo(gray, CV_32F, 1.0 / 255);
  cv::Sobel(gray, gx, CV_32F, 1, 0);
  cv::Sobel(gray, gy, CV_32F, 0, 1);
  lsfm::FdcLBD<float, lsfm::LineSegment<float>, float> lbd(gx, gy);
  lbd.createMat(lsfm::directedSegments(view.segments, view.graph), view.lbd);
  return view;
}

const View a = describe(img_a), b = describe(img_b);
const lsfm::LineGraphMatcher<float> matcher;
const lsfm::LineGraphMatches<float> matches =
    matcher.match(a.segments, a.graph, a.lbd, b.segments, b.graph, b.lbd);
// matches.lines: indices into a.segments and b.segments, best first
// matches.nodes: node indices of a.graph and b.graph
```

With matched points of the two images, from a point matcher:

```cpp
// (point in a, point in b), pixel centers at whole numbers, as the segments
const lsfm::LineGraphMatcher<float>::PointMatchVector points = match_points(img_a, img_b);
const auto with_points = matcher.match(a.segments, a.graph, a.lbd, b.segments, b.graph, b.lbd, points);
```

A segment pair gains support from each point beside the segment in the first
image whose partner lies at the same place beside the other segment. The points
also add candidates that the descriptors alone would leave out. A wrong point
rarely supports anything, so the points need no filtering. `point_weight = 0`
turns them off.

Segments shorter than `min_length` (15 pixels) are not matched. The distance
thresholds of `LineGraphMatcherOptions` fit appearance rows of unit length, as
LBD's are. With an empty matrix for both images, the matcher compares the
graph descriptors only.

An image that is matched to several others is prepared once. The matches are the
same, and the work that concerns one image only is not repeated:

```cpp
const auto view_a = matcher.prepare(a.segments, a.graph, a.lbd);
const auto view_b = matcher.prepare(b.segments, b.graph, b.lbd);
const lsfm::LineGraphMatches<float> same = matcher.match(view_a, view_b);
```

A view holds copies, so it does not need what it was made from. It belongs to the
settings of its matcher; a matcher with others rejects it.

The matcher shares its work between the threads of `cv::parallel_for_`, whose
number does not change the matches. `bench_line_graph` measures it:

```bash
bazel run -c opt //libs/lfd:bench_line_graph
```

### Stereo Line Matching

For **rectified** stereo pairs: `StereoLineFilter` proposes candidates on
corresponding rows with similar orientation and vertical overlap, then
descriptors decide with a left-right check (see `examples/lfd/src/dsc_test.cpp`).
Unrectified (essential or fundamental matrix) matching is not implemented.

```cpp
#include <lfd/StereoLineMatcher.hpp>

using Fdc = FdcGenericLR<float, LsdCC<float>::LineSegment, GchGradImgInterpolate<float>>;
cv::Ptr<Fdc> fdcL = /* descriptor creator on the left image */;
cv::Ptr<Fdc> fdcR = /* descriptor creator on the right image */;

StereoLineMatcher<float, LsdCC<float>::LineSegmentVector> matcher(fdcL, fdcR, left_image.rows);
StereoLineMatcher<float, LsdCC<float>::LineSegmentVector>::match_vector matches;
matcher.match(lines_left, lines_right, matches);
```

### Motion-Based Matching

Consecutive frames, with candidates gated by an average image motion
(see `examples/lfd/src/motion_match_test.cpp`):

```cpp
#include <lfd/MotionLineMatcher.hpp>

MotionLineMatcher<float, LsdCC<float>::LineSegmentVector> matcher(fdcNew, fdcPrev, width, height);
MotionLineMatcher<float, LsdCC<float>::LineSegmentVector>::match_vector matches;
std::pair<float, float> avg_motion(dx, dy);  // expected shift in pixels
matcher.match(lines_now, lines_before, avg_motion, matches);
```

## Type Support

The library supports multiple template instantiations:

```cpp
#include <lfd/FeatureDescriptorLBD.hpp>
#include <lfd/StereoLineMatcher.hpp>

// Single precision
lsfm::FdLBD<float> desc_f;  // one LBD descriptor
lsfm::StereoLineMatcher<float> matcher_f;

// Double precision
lsfm::FdLBD<double> desc_d;
lsfm::StereoLineMatcher<double> matcher_d;

// A descriptor creator also takes the segment type and what it samples
using GradientDescriptor =
    lsfm::FdcGeneric<float, lsfm::LineSegment<float>, lsfm::GchGradInterpolate<float>>;
```

## Configuration

`StereoLineMatcher`, `MotionLineMatcher`, their filters and `FmBruteForce` take
options by name through the `OptionManager` interface
(`utility/option_manager.hpp`): `setOption(name, value)` sets one, and
`getOptions()` lists those an object has, with their values and descriptions. A
name the object does not know and a value out of range are ignored. The filter
and the brute-force matcher inside a line matcher are objects of their own, with
options of their own. `LineGraphMatcher` takes a `LineGraphMatcherOptions` struct
instead.

```cpp
#include <lfd/MotionLineMatcher.hpp>
#include <lfd/StereoLineMatcher.hpp>
#include <lsd/lsd_cc.hpp>

using Lines = lsfm::LsdCC<float>::LineSegmentVector;

void configure(lsfm::StereoLineMatcher<float, Lines>& stereo, lsfm::MotionLineMatcher<float, Lines>& motion) {
    stereo.setOption("distTh", 4.5);  // largest descriptor distance of a match, 0 = no limit

    // the filter decides which pairs are compared
    stereo.getFilter().setOption("height", 480);       // image height in pixels
    stereo.getFilter().setOption("maxDisPx", 100);     // largest disparity of the midpoints in pixels
    stereo.getFilter().setOption("angleTh", 10);       // largest angle between the two lines in degrees
    stereo.getFilter().setOption("minYOverlap", 0.6);  // part of a line's height both share, above 0 up to 1

    stereo.getMatcher().setOption("k", 3);       // best candidates kept for each left line, 0 = all
    stereo.getMatcher().setOption("radius", 8);  // largest descriptor distance of a candidate, 0 = no limit

    motion.setOption("distTh", 20);  // pixels from the moved predecessor, 0 = no limit
    motion.getMatcher().setOption("k", 3);
}
```

`motion.setOption("distTh", ...)` also sets `maxPixelDist` of its filter. The
angle threshold and the image size of the motion matcher are constructor
arguments only.

## Dependencies

- **OpenCV**: cv::Mat, cv::Point, etc. for image data
- **Geometry library**: Vec2, Vec3, Line, LineSegment types
- **Utility library**: OptionManager for configuration

## Performance Considerations

1. **Descriptor Computation**: Compute once, reuse for multiple matchings
2. **Match Filtering**: Apply geometric constraints early for pruning
3. **Memory**: Descriptors stored efficiently as packed binary or floating-point
4. **Parallelization**: Matching loop can be parallelized for large feature sets

## Python Bindings

The `le_lfd` Python module exposes descriptors, matchers, and filters with
zero-copy NumPy integration. See [`python/README.md`](python/README.md) for
the full API reference.

```python
import le_lsd, le_lfd

det = le_lsd.LsdCC()
det.detect(img)
segs = det.line_segments()

creator = le_lfd.FdcLBD(gx, gy)
descriptors = creator.create_list(segs)
```

```bash
bazel build //libs/lfd/python:le_lfd
bazel test  //libs/lfd/python:test_le_lfd
```

## See Also

- [Edge Detection Library](../edge/README.md) - For line feature extraction
- [LSD Library](../lsd/README.md) - For line segment detection
- [Geometry Library](../geometry/README.md) - For geometric primitives
- [Image Processing Library](../imgproc/README.md) - Image processing and gradient operators
- [Evaluation Library](../eval/README.md) - Performance measurement
- [Utility Library](../utility/README.md) - ValueManager and core utilities
- [LFD Examples](../../examples/lfd/README.md) - Demonstration programs
- [LFD Python Bindings](python/README.md) - Python API reference
- [Line Feature Demo](../../examples/notebooks/demo_line_features.ipynb) - Interactive Rerun demo
- [Main README](../../README.md) - Project overview
