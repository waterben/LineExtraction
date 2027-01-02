# Line Segment Detector (LSD) Library

Comprehensive collection of line segment detection algorithms with configurable parameters. Supports multiple detection methods from classical algorithms to modern statistical approaches.

## Overview

How the detectors work, and which one to take: [line detectors](../../docs/concepts/line-detectors.md),
[presets](../../docs/concepts/detector-presets.md) and [line graph](../../docs/concepts/line-graph.md).

The `lsd` library provides implementations of various line segment detection algorithms:

- **LSD (LsdFGioi)** - The LSD of Grompone von Gioi, Jakubowicz, Morel and Randall, with NFA-based validation
- **EDLines (LsdEDLZ)** - Edge Drawing Lines algorithm with anchor-based detection
- **Burns (LsdBurns)** - Classic gradient-based line extraction with directional partitioning

> **License note:** `LsdEDLZ` (`lsd/lsd_edlz.hpp`) and `LsdFGioi`
> (`lsd/lsd_fgioi.hpp`) wrap third-party code that is not MIT licensed
> (EDLines, and the AGPL-3.0 LSD by Grompone von Gioi). They are in the
> separate target `//libs/lsd:lib_lsd_contrib`;
> `lib_lsd` does not link them. See
> [third-party/contrib/lsd_external](../../third-party/contrib/lsd_external/README.md).

### LSD Pipeline

All detectors follow a common pipeline, differing in how each stage is implemented:

```
  ┌─────────┐     ┌──────────┐     ┌─────────────┐     ┌───────────┐     ┌────────────┐
  │  Input   │────→│ Gradient │────→│   Edge /     │────→│  Segment  │────→│  Validate  │
  │  Image   │     │ (Gx, Gy)│     │  Region Grow │     │  Fitting  │     │  (NFA/len) │
  └─────────┘     └──────────┘     └─────────────┘     └───────────┘     └────────────┘
                                                              │                  │
                                                              ▼                  ▼
                                                      line segment         accepted /
                                                      candidates           rejected
```

### Algorithm Comparison

| Algorithm | Edge Method | Grouping | Validation | Notes |
|-----------|-------------|----------|------------|-------|
| **LsdCC** | NMS + Linking | Connected components | Length | General-purpose |
| **LsdCP** | NMS + Pattern | Pattern matching | Length + gap | Handles fragmented edges |
| **LsdEDLZ** | Anchor + Drawing | Edge drawing | Helmholtz | Optional NFA validation |
| **LsdFGioi** | Region growing | Directional regions | NFA (Helmholtz) | Statistically principled |
| **LsdBurns** | Gradient partition | Directional buckets | Length | Classic, well-understood |
| **LsdFBW** | Gradient threshold | Region growing | Length | Angle tolerance `angle_th` |
| **LsdEL** | NMS + Linking | Edge linking | Length | Simple, configurable |
| **LsdEP** | NMS + Pattern | Edge patterns | Length | Pattern-aware linking |
| **LsdHoughP** | Sobel thresh | Probabilistic Hough | Votes | OpenCV-based |

How well and how fast each of them finds the lines of photos is measured in
[Detector Scores](../../docs/results/detector-scores.md).

## Architecture

The library uses a template-based class hierarchy:

```
LdBase (abstract base)
  └─ LsdBase (line segment base)
       ├─ LsdEDLZ (EDLines algorithm)
       ├─ LsdFGioi (LSD of Grompone von Gioi et al.)
       ├─ LsdBurns (Burns algorithm)
       └─ LsdExt (also gives the points behind each segment)
            ├─ LsdCC, LsdCP (connected components)
            ├─ LsdEL, LsdEP (edge linking)
            └─ LsdLd (segments along detected lines)
```

### Type Parameters

All detectors are template classes supporting flexible types:

```cpp
// Template parameters, the shape of every detector
template <class FT, template <class> class LPT>
class LsdDetector : public lsfm::LsdBase<FT, LPT> { };

// FT: Floating-point type (float, double, long double)
// LPT: Line point template (Vec2, Vec3, etc.)
```

Common instantiations:

```cpp
lsfm::LsdEDLZ<float>      // Single-precision float lines
lsfm::LsdEDLZ<double>     // Double-precision float lines
```

## Core Components

### 1. Base Classes

#### LdBase<FT, LPT>

Abstract base class defining the line detection interface:

```cpp
#include <lsd/ld_base.hpp>

// Pure virtual interface
virtual void detect(const cv::Mat& image) = 0;
virtual const LineVector& lines() const;
virtual const DataDescriptor& imageDataDescriptor() const;
virtual const ImageData& imageData() const;
// Override it as well if a layer is computed on request, so that only that one is computed
virtual const cv::Mat imageData(const std::string& name) const;
```

**Features:**

- Abstract interface for all line detectors
- Parametrizable via ValueManager
- Auxiliary image data support (gradients, edges)
- Line data descriptor for structured output

#### LsdBase<FT, LPT>

Extends LdBase with line segment support:

```cpp
#include <lsd/lsd_base.hpp>

// Get detected lines as segments
const LineSegmentVector& lineSegments() const;

// Get line endpoints as 4-element vectors (x1, y1, x2, y2)
const EndPointVector& endPoints() const;

// Convenience detection methods
void detect(const cv::Mat& image, LineSegmentVector& segments);
void detect(const cv::Mat& image, EndPointVector& endpoints);
```

**Features:**

- Line segment representation with full geometric info
- Lazy conversion between line and endpoint formats
- Consistent interface across all detectors

#### LsdExt<FT, LPT, PT>

Extended interface for internal data access:

```cpp
#include <lsd/lsd_base.hpp>

// Get edge segment support information
const EdgeSegmentVector& lineSupportSegments() const;
const PointVector& points() const;
const IndexVector& indexes() const;
```

**Use cases:**

- Algorithm analysis and debugging
- Detailed visualization of detection process
- Support region examination

### 2. Detection Algorithms

#### EDLines (LsdEDLZ)

Edge Drawing Lines algorithm - edge-based detection from anchor points. Needs
`//libs/lsd:lib_lsd_contrib` (third-party code, see the license note above).

```cpp
#include <lsd/lsd_edlz.hpp>

// Create detector with parameters
lsfm::LsdEDLZ<float> detector(
    10.0f,    // Gradient threshold (5-20)
    2.0f,     // Anchor threshold (1-5)
    2,        // Scan intervals (1-3)
    15,       // Minimum line length (pixels)
    2.0f,     // Fit error threshold (pixels)
    false     // Validate with NFA
);

// Detect lines
cv::Mat image = cv::imread("input.png", cv::IMREAD_GRAYSCALE);
detector.detect(image);

// Access results
const auto& segments = detector.lineSegments();
const auto& endpoints = detector.endPoints();

// Access auxiliary data
const auto& imageData = detector.imageData();
const auto& descriptor = detector.imageDataDescriptor();
for (size_t i = 0; i < imageData.size(); ++i) {
    std::cout << descriptor[i].name << ": " << descriptor[i].description << std::endl;
}
```

**Available Auxiliary Data:**

- `gx`: Gradient in x direction
- `gy`: Gradient in y direction
- `mag`: Gradient magnitude
- `th_mag`: Thresholded gradient magnitude
- `dir_map`: Direction map
- `edge_map`: Edge map

**Configuration:**

- Parametrize via options: `detector.gradientThreshold(15.0f);`
- Or use initializer list: `LsdEDLZ<float>({{"grad_th", 15}})`

#### LSD (LsdFGioi)

The LSD of Grompone von Gioi, Jakubowicz, Morel and Randall; the class is named
after its first author. It validates each segment by its Number of False Alarms
(NFA). Needs `//libs/lsd:lib_lsd_contrib` (wraps AGPL-3.0 code, see the license
note above).

```cpp
#include <lsd/lsd_fgioi.hpp>

// Create detector
lsfm::LsdFGioi<float> detector(
    2.0f,         // Quantization error bound (0-5)
    22.5f,        // Angle tolerance in degrees (10-45)
    0.0f,         // NFA log threshold (0-5)
    0.7f,         // Density threshold (0.5-0.9)
    1024          // Gradient magnitude bins (1024-4096)
);

// Detect lines
detector.detect(image);

// Access line data with precision information
const auto& segments = detector.lineSegments();

// Access line-specific data (width, precision, NFA)
const auto& data = detector.lineData();  // one entry per segment
```

**Line Statistics:**

- Width: Support region width
- Precision: Confidence/precision measure
- NFA: -log10 of the Number of False Alarms, so a larger value is more significant

#### Burns Algorithm (LsdBurns)

Classic gradient-based line extraction with directional partitioning.

```cpp
#include <lsd/lsd_burns.hpp>

// Create detector
lsfm::LsdBurns<float> detector(
    0.004f,          // Lower threshold (normalized, 0-1)
    0.012f,          // Upper threshold (normalized, 0-1)
    5,               // Minimum pixels (5-20)
    12,              // Direction partitions (4-255)
    lsfm::BURNS_NMS  // Use Non-Maxima Suppression
);

// Detect lines
detector.detect(image);

// Access results
const auto& segments = detector.lineSegments();

// Change the two thresholds of the gradient magnitude (normalized)
detector.threshold(0.004f, 0.012f);
```

**Configuration Options:**

- `nms_th_low`: Lower threshold (normalized)
- `nms_th_high`: Upper threshold (normalized)
- `edge_min_pixels`: Minimum segment length
- `edge_partitions`: Direction discretization
- `line_flags`: Enable/disable NMS

#### Common to LsdCC, LsdCP, LsdFBW, LsdEL and LsdEP

[Line detectors](../../docs/concepts/line-detectors.md) says how these five work. The
arguments in the examples below are the defaults. `nms_th_low` and `nms_th_high` are
shares (0-1) of the largest gradient magnitude the image type allows. For photos, take a
[preset](../../docs/concepts/detector-presets.md) instead.

The flags `EL_USE_PRECISE_SPE`, `EP_USE_PRECISE_SPE` and `LD_USE_PRECISE_SPE` change
nothing with the default estimator of the support points (`PixelEstimator`), which gives
whole pixels. They need a `SubPixelEstimator` as the `SPE` template argument and
floating-point support points.

`detector.value("name", x)` changes a parameter and `detector.values()` lists all of
them with value and description. All but `LsdFBW` can also be constructed from names
and values: `lsfm::LsdCC<float> detector({{"edge_min_pixels", 20}});`. All but
`LsdFBW` give the support points of the segments too: segment `i` was fitted to the
`points()` in the range `lineSupportSegments()[i]`.

#### LsdCC

```cpp
#include <lsd/lsd_cc.hpp>

lsfm::LsdCC<float> detector(
    0.004f,  // nms_th_low: lower gradient threshold
    0.012f,  // nms_th_high: upper threshold, a chain starts at a pixel above it
    10,      // edge_min_pixels: fewest support pixels of a segment
    0,       // edge_max_gap: widest gap in pixels bridged while linking
    2.0f,    // split_error_distance: a segment is split at pixels farther off
    0        // line_flags: CC_FIND_NEAR_COMPLEX, CC_CORNER_RULE, CC_ADD_THICK_PIXELS
);
detector.detect(image);
const auto& segments = detector.lineSegments();

detector.value("nms_th_low", 0.01f);
detector.value("nms_th_high", 0.03f);
detector.minPixels(20);
```

`imageData()` holds `gx`, `gy`, `mag`, `edge_map` and `segment_map`.

#### LsdCP

The parameters of `LsdCC`, and a pattern tolerance:

```cpp
#include <lsd/lsd_cp.hpp>

lsfm::LsdCP<float> detector(
    0.004f,  // nms_th_low
    0.012f,  // nms_th_high
    10,      // edge_min_pixels
    0,       // edge_max_gap
    2.0f,    // split_error_distance
    2,       // edge_pattern_tolerance: how much a pattern may change before a new one starts
    0        // line_flags: CP_FIND_NEAR_COMPLEX, CP_CORNER_RULE, CP_MERGE (merge instead of split)
);
detector.detect(image);
const auto& segments = detector.lineSegments();

detector.value("edge_pattern_tolerance", 3);
```

`imageData()` holds the same layers as that of `LsdCC`.

#### LsdFBW

```cpp
#include <lsd/lsd_fbw.hpp>

lsfm::LsdFBW<float> detector(
    0.004f,  // nms_th_low: a region grows over pixels above it
    0.012f,  // nms_th_high: a region starts at a pixel above it
    0,       // edge_min_pixels: fewest pixels of a region, 0 derives it from image size and angle_th
    22.5f,   // angle_th: gradient angle tolerance in degrees
    0        // line_flags: FBW_NMS, FBW_PATAN (faster, less exact atan2)
);
detector.detect(image);
const auto& segments = detector.lineSegments();

detector.threshold(0.01f, 0.03f);
detector.angleThreshold(15.0f);
detector.flags(lsfm::FBW_NMS);
```

`imageData()` holds `gx`, `gy`, `mag` and `th_dir`: the direction of the edge in
radians, perpendicular to the gradient, at the pixels that passed the threshold, and -5
elsewhere.

#### LsdEL

```cpp
#include <lsd/lsd_el.hpp>

lsfm::LsdEL<float> detector(
    0.004f,  // nms_th_low
    0.012f,  // nms_th_high
    10,      // edge_min_pixels
    2.0f,    // split_error_distance
    5,       // split_min_length: fewest pixels of a piece after splitting
    0.0f,    // nfa_log_e: acceptance threshold of the NFA test, used with EL_USE_NFA
    0        // line_flags: EL_USE_NFA, EL_USE_PRECISE_SPE (see above)
);
detector.detect(image);
const auto& segments = detector.lineSegments();

detector.value("edge_max_gap", 1);  // default 3
detector.flags(lsfm::EL_USE_NFA);
```

`imageData()` holds `gx`, `gy`, `dir`, `mag` and `edge_map`.

#### LsdEP

```cpp
#include <lsd/lsd_ep.hpp>

lsfm::LsdEP<float> detector(
    0.004f,  // nms_th_low
    0.012f,  // nms_th_high
    10,      // edge_min_pixels
    2.0f,    // split_error_distance
    5,       // split_min_length
    2,       // edge_pat_tol: pattern tolerance
    3,       // edge_max_gap
    3.0f,    // edge_mag_mul: a pixel this many times stronger than the current one is not linked
    5.0f,    // edge_mag_th: an absolute value of the squared gradient magnitude
    0        // line_flags: EP_USE_PRECISE_SPE
);
detector.detect(image);
const auto& segments = detector.lineSegments();

detector.value("edge_pat_tol", 3);
```

`imageData()` holds the same layers as that of `LsdEL`.

#### LsdHough and LsdLdES

A line detector gives infinite lines. These two trace the edge pixels along them and
return segments. `LdHough` (`lsd/lsd_hcv.hpp`) is such a line detector, OpenCV's
standard Hough transform on an edge map of its own. `LsdHough<float>`, in the same
header, traces that edge map. `LsdLdES` (`lsd/lsd_ld.hpp`) takes the line detector
as template argument and traces the map of a second edge source, its template
parameter `ESOURCE`, by default the Sobel gradient with non-maximum suppression.

```cpp
#include <lsd/lsd_hcv.hpp>  // LdHough; includes lsd_ld.hpp, which has LsdLdES

lsfm::LsdLdES<lsfm::LdHough<float>> detector(
    0.004f,  // nms_th_low
    0.012f,  // nms_th_high
    10,      // edge_min_pix: fewest pixels of a segment along a line
    3,       // edge_max_gap: widest gap in pixels bridged along a line
    0        // line_flags: LD_TRACER_DIRMAP (trace the direction map), LD_USE_PRECISE_SPE
);
detector.value("hough_vote_th", 100);  // default 150: a line with fewer votes is dropped
detector.detect(image);
const auto& segments = detector.lineSegments();
const auto& lines = detector.lineDetector().lines();  // the lines that were traced
```

Both edge sources know `nms_th_low`, `nms_th_high` and a few more. `value()` sets
such a parameter in both and reads that of the traced one. To set only one of the
two, go through `lineDetector()` or `edgeSource()`.

#### LsdEDTA

`LsdEDTA` (`lsd/lsd_edta.hpp`) is a wrapper for the first Edge Drawing library of its
authors. It is deprecated: use [`LsdEDLZ`](#edlines-lsdedlz). That library is not
part of this repository. The header only declares the function it calls,
`LS* DetectLinesByED(unsigned char* srcImg, int width, int height, int* pNoLS)`, so a
program that uses `LsdEDTA` links only with a library of yours that defines it.
There are no parameters, and there is no example here because it would not run.

### LsdEL with other edge sources

`lsd/lsd_el_variants.hpp` names `LsdEL` with other ways to find the edges than
the Sobel gradient, as types of `ElVariants<FT>`:

| Edge source | Types |
|-------------|-------|
| Quadrature filters, extrema of the odd response | `QfstOdd`, `SqOdd`, `SqfOdd`, `SqlgfOdd` |
| Quadrature filters, zero crossings of the even response | `QfstEven`, `SqEven`, `SqfEven`, `SqlgfEven` |
| Phase congruency | `Pclg`, `Pcsq`, `Pclsq`, `Pclsqf` |
| Morphological color gradient | `Rmg` (gray image), `Rcmg` (three channels) |

```cpp
#include <lsd/lsd_el_variants.hpp>

lsfm::ElVariants<double>::SqfEven detector;
detector.detect(image);
```

A variant with a quadrature filter, one of the first three rows, also lists the
filter's responses in `imageDataDescriptor()`: `even`, `odd`, `energy` and
`phase`, the latter `atan2(even, odd)` in radians.

The header defines `USE_PERIODIC_FFT`, so include it before any header of
`imgproc` in the same translation unit.

`lsd/lsd_el_susan.hpp` adds `ElSusanVariants<FT>::Susan`, `LsdEL` with the SUSAN
gradient. That gradient is for research use only, so the header is in the target
`//libs/lsd:lib_lsd_susan`, tagged `contrib`; `lib_lsd` does not link it. See
[third-party/contrib/imgproc_external](../../third-party/contrib/imgproc_external/README.md).

### 3. Line Graph

`LineGraphBuilder` (`lsd/line_graph.hpp`) turns the segments of a detector into
a `LineGraph`: which segments meet, where, and how certain that point is.

```cpp
#include <lsd/line_graph.hpp>
#include <lsd/lsd_el.hpp>

lsfm::LsdEL<double> detector;
detector.detect(image);
const lsfm::LineGraph<double> graph = lsfm::LineGraphBuilder<double>().build(detector);

for (const auto& node : graph.nodes()) {
    // node.type, node.position, node.covariance (xx, xy, yy), node.validated
}
```

- **Edges** are the segments: edge `i` is `detector.lineSegments()[i]`. An edge
  runs so that its brighter side is on its right, y pointing down, so both sides
  of a bar give different edges. `chain` names the edge chain the segment was
  split from.
- **Nodes** are the points where segments end or meet:

  | Type | Meaning |
  |------|---------|
  | `Endpoint` | one segment ends and meets no other |
  | `Bend` | one edge chain changes direction by less than `min_angle` |
  | `Corner` | one edge chain bends |
  | `L` | two chains end at one point |
  | `T` | a segment ends on a straight line; flagged as a possible `occlusion` |
  | `Y` | three segments end, no two in line |
  | `X` | two straight lines cross |
  | `Multi` | any other meeting |

- **Position and covariance** come from a least-squares fit to the lines that
  meet, each weighted by its uncertainty (`lsd/line_uncertainty.hpp`), which the
  scatter of the segment's support points gives.
- **Validation** tests each branch of a junction against chance: along it, enough
  gradients must point across the segment, to the side of its contrast. A branch
  without that evidence leaves the junction. It needs a detector that provides
  the `gx` and `gy` image data; without them no junction is `validated`.

Any detector works. The support points come from detectors derived from `LsdExt`;
for others the uncertainty is a rule of thumb from the segment's length. Only
`LsdCC`, `LsdCP`, `LsdEL`, `LsdEP` and `LsdChains` of
[`lib_gpu`](../gpu/README.md#points-chains-and-the-line-graph) also tell the edge
chains; for others a corner is reported as `L`.

On textured photos most of the build goes into very short segments.
`LineGraphOptions::min_length` leaves those shorter than it out of the junctions,
while each keeps its edge. At 8 px the build is about three times faster than
with every segment (0, the default), and junctions between short pieces are lost.
See the [line graph report](../../docs/results/line-graph.md#short-segments).

`LineGraph::constraints()` exports the validated junctions for a reconstruction,
as flat arrays: junction `j`, seen at `positions[j]` with `covariances[j]`, lies
on the lines `lines[offsets[j]]` to `lines[offsets[j + 1] - 1]`. Where
`occlusions[j]` is set, at every T, the lines meet in the image but may not in
space. An `X` can be accidental too; `types` tells it.

`LineGraph.FindsRenderedCorners` holds the quality on rendered scenes of
overlapping rectangles (blur 0.7 px, gray-value noise of 0 and 5): at least 90 %
of the validated junctions are real, and at least 90 % of the known ones that
stand 10 px or more from the next are found within 2 px. Three further sets of 48
such scenes, each with both noise levels, give 96.5 to 98.4 % and 91.5 to 96.7 %.
Of all known junctions 79 to 88 % are found: closer together, the edges between
them are too short for the detector to report. The mean squared error, normalized
by the reported covariance, is 2.2 to 2.5 where 2 is exact.
`LineGraph.ReportsFurtherRenderedScenes` prints these figures:

```bash
bazel test //libs/lsd:test_line_graph --test_output=all \
    --test_filter=LineGraph.ReportsFurtherRenderedScenes
```

On photos the graph finds about half of the junctions that the annotated
segments imply: 48.5 % on Wireframe and 55.0 % on York Urban, within 3 px. Only
14 % and 8 % of the found junctions are annotated. That is a lower bound of the
precision, because the annotations mark only the lines people found important.
Junctions with two segments of at least 50 px are far more often annotated (63.2
% and 33.8 %), but there are only a few of them. See the [line graph
report](../../docs/results/line-graph.md).

### 4. Line Uncertainty

A `LineUncertainty` (`lsd/line_uncertainty.hpp`) says how well a segment is known:
`offset_variance`, of a shift across the line in square pixels, and `angle_variance`,
of its angle in square radians, both at `anchor`, the centroid of the support along
the line. `varianceAt(position)` gives the variance across the line elsewhere; it
grows away from the anchor. `estimateLineUncertainty` takes the segment and the
support points it was fitted to, and uses their scatter. For a detector that gives no
support points, it takes the segment alone and goes by its length.

```cpp
#include <lsd/line_uncertainty.hpp>
#include <lsd/lsd_cc.hpp>

lsfm::LsdCC<double> detector;
detector.detect(image);
const auto& segments = detector.lineSegments();

for (size_t i = 0; i < segments.size(); ++i) {
    const auto& support = detector.lineSupportSegments()[i];
    const auto uncertainty = lsfm::estimateLineUncertainty(
        segments[i], detector.points().begin() + support.begin(), detector.points().begin() + support.end());
    // variance across the line at its start point, in square pixels
    const double at_start = uncertainty.varianceAt(segments[i].start());
}

// from the length alone
const auto rough = lsfm::estimateLineUncertainty(segments.front());
```

A `LineUncertaintyOptions` as last argument sets the error model: `min_point_std`
(0.29 px), the least standard deviation of a point across the line;
`correlation_length` (3), the number of neighboring points that count as one
measurement; and `common_std` (0.2 px), an error all points of a line share.

## Usage Examples

### Basic Line Detection

```cpp
#include <lsd/lsd_edlz.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

int main() {
    // Load image
    cv::Mat image = cv::imread("image.jpg", cv::IMREAD_GRAYSCALE);

    // Create and configure detector
    lsfm::LsdEDLZ<float> detector;
    detector.gradientThreshold(12.0f);
    detector.minLength(20);

    // Detect lines
    detector.detect(image);

    // Get results
    const auto& lines = detector.lineSegments();
    std::cout << "Detected " << lines.size() << " lines" << std::endl;

    // Process each line
    for (const auto& line : lines) {
        auto p1 = line.startPoint();
        auto p2 = line.endPoint();
        std::cout << "Line from (" << p1.x() << ", " << p1.y() << ") to ("
                  << p2.x() << ", " << p2.y() << ")" << std::endl;
    }

    return 0;
}
```

### Comparing Multiple Detectors

```cpp
#include <lsd/lsd_edlz.hpp>
#include <lsd/lsd_fgioi.hpp>
#include <lsd/lsd_burns.hpp>

void compare_detectors(const cv::Mat& image) {
    // EDLines detector
    lsfm::LsdEDLZ<float> edlines;
    edlines.detect(image);
    std::cout << "EDLines: " << edlines.lineSegments().size() << " lines" << std::endl;

    // FGioi detector
    lsfm::LsdFGioi<float> fgioi;
    fgioi.detect(image);
    std::cout << "FGioi: " << fgioi.lineSegments().size() << " lines" << std::endl;

    // Burns detector
    lsfm::LsdBurns<float> burns;
    burns.detect(image);
    std::cout << "Burns: " << burns.lineSegments().size() << " lines" << std::endl;
}
```

### Accessing Auxiliary Data

```cpp
void analyze_gradients(const cv::Mat& image) {
    lsfm::LsdEDLZ<float> detector;
    detector.detect(image);

    // Get descriptor for all data layers
    const auto& descriptor = detector.imageDataDescriptor();
    const auto& data = detector.imageData();

    std::cout << "Available data layers:" << std::endl;
    for (size_t i = 0; i < descriptor.size(); ++i) {
        std::cout << "  " << descriptor[i].name << ": "
                  << descriptor[i].description << std::endl;
        std::cout << "    Size: " << data[i].rows << "x" << data[i].cols
                  << " Type: " << data[i].type() << std::endl;
    }

    // Access specific layer by name
    cv::Mat magnitude = detector.imageData("mag");
    if (!magnitude.empty()) {
        cv::Mat norm_mag;
        cv::normalize(magnitude, norm_mag, 0, 255, cv::NORM_MINMAX, CV_8U);
        cv::imshow("Gradient Magnitude", norm_mag);
    }
}
```

### Strong or Weak Edges

```cpp
void strong_edges_only(const cv::Mat& image) {
    lsfm::LsdEDLZ<float> detector(
        15.0f,  // Gradient threshold: weaker gradients are no edge
        5.0f,   // Anchor threshold: how far an anchor stands out from its neighbors
        2,      // Scan interval: anchors are searched in every second row and column
        30,     // Minimum line length
        2.0f,   // Fit error
        false   // No NFA validation
    );

    detector.detect(image);
}

void weak_edges_too(const cv::Mat& image) {
    lsfm::LsdEDLZ<float> detector(
        5.0f,   // Lower gradient threshold
        1.0f,   // Lower anchor threshold: more anchors
        1,      // Every row and column is searched for anchors
        10,     // Shorter minimum length
        1.0f,   // Tighter fit error
        true    // NFA validation
    );

    detector.detect(image);
}
```

For settings chosen by measurement, see the [detector presets](../../docs/concepts/detector-presets.md).

### Accepted Parameter Values

A detector refuses a value it cannot work with: constructor and setter throw a
`cv::Exception` (a `RuntimeError` in Python) and the old value stays. Every value
it takes gives a result on an image of any size, down to a single pixel. An empty
image is refused.

| Parameter | Detectors | Lowest | Highest |
|-----------|-----------|--------|---------|
| `edge_min_pixels` | `LsdBurns`, `LsdCC`, `LsdCP` | 2 | |
| `edge_min_pixels` | `LsdFBW` | 0 | |
| `edge_max_gap` | `LsdCC`, `LsdCP`, `LsdEL`, `LsdEP` | 0 | |
| `split_error_distance` | `LsdCC`, `LsdCP`, `LsdEL`, `LsdEP` | 0 | |
| `edge_partitions` | `LsdBurns` | 4 | 255 |
| `angle_th` | `LsdFBW` | above 0 | 90 |
| `angle_th` | `LsdFGioi` | above 0 | 179 |
| `density_th` | `LsdFGioi` | 0 | 1 |
| `quant_error` | `LsdFGioi` | 0 | |
| `bins` | `LsdFGioi` | 1 | 2^20 |
| `min_len` | `LsdEDLZ` | | 2^20 |
| `hough_rho` | `LsdHoughP`, `LdHough` | above 0 | 100 |
| `hough_theta` | `LsdHoughP`, `LdHough` | above 0 | pi |

With `edge_min_pixels` 0, `LsdFBW` derives the number from each image. Angles are
in degrees, `hough_theta` is in radians, distances are in pixels.

The two resolutions of the Hough transform also have to fit the image: `detect`
throws if they are too coarse to tell its lines apart, or so fine that the votes
would take more than 256 MB.

## Performance

[Detector Scores](../../docs/results/detector-scores.md) gives precision, recall,
F1, lines per image and time per image of the nine detectors in the table above,
measured on photos with their defaults and with the shipped presets.

## Dependencies

- OpenCV 4.0+ (core, imgproc)
- Standard C++ library (STL)
- Geometry library (geometry primitives and operations)
- Image processing utilities (imgproc library)
- Edge detection utilities (edge library)

## Integration with Other Libraries

### With Geometry Library

```cpp
#include <lsd/lsd_edlz.hpp>
#include <geometry/line.hpp>

// Line segments can be converted to Line objects
lsfm::LsdEDLZ<float> detector;
detector.detect(image);

const auto& segments = detector.lineSegments();
for (const auto& seg : segments) {
    // A segment is a line with two ends; only the segment has a length
    lsfm::Line<float> line = seg;
    auto length = seg.length();
}
```

### With Edge Library

```cpp
// Burns detector uses configurable gradient computation
#include <lsd/lsd_burns.hpp>
#include <imgproc/derivative_gradient.hpp>

// Template allows custom gradient computation strategies
using MyGradient = lsfm::DerivativeGradient<
    uchar, short, int, float,
    lsfm::ScharrDerivative,
    lsfm::QuadraticMagnitude>;

lsfm::LsdBurns<float, lsfm::Vec2, lsfm::Vec2i, MyGradient> detector;
```

## Thread Safety

- Detector instances are **not thread-safe**: Each thread must use its own detector instance
- `detect()` method modifies internal state (parameter binding, caching)
- Multiple detectors can process different images in parallel

```cpp
// Safe: One detector per thread
#pragma omp parallel for
for (int i = 0; i < images.size(); ++i) {
    lsfm::LsdEDLZ<float> detector;  // Thread-local
    detector.detect(images[i]);
}

// Unsafe: Shared detector across threads
lsfm::LsdEDLZ<float> detector;  // Shared
#pragma omp parallel for
for (int i = 0; i < images.size(); ++i) {
    detector.detect(images[i]);  // Race condition!
}
```

## Common Issues and Solutions

### No Lines Detected

```cpp
// Increase sensitivity
detector.gradientThreshold(5.0f);      // Lower threshold
detector.minLength(5);                 // Accept shorter lines
detector.validate(false);              // Disable validation
```

### Too Many False Positive Lines

```cpp
// Decrease sensitivity
detector.gradientThreshold(20.0f);     // Higher threshold
detector.minLength(50);                // Require longer lines
detector.validate(true);               // Enable NFA validation
```

## Code Examples Location

Complete examples are available in:

- `examples/lsd/` - Standalone detector demonstrations
- `apps/line_analyzer/` - Qt-based interactive analysis tool
- `evaluation/performance/` - Benchmarking scripts

## References

1. **EDLines Algorithm**
   - Akinlar, C., & Topal, C. (2013). "Edge Drawing: A Fast Edge Detection Algorithm"

2. **LSD (LsdFGioi)**
   - Grompone von Gioi, R., Jakubowicz, J., Morel, J.-M., & Randall, G. (2010). "LSD: A Fast Line Segment Detector with a False Detection Control"

3. **Burns Algorithm**
   - Burns, J. B., et al. (1986). "Extracting Straight Lines"

## See Also

- [Edge Library](../edge/README.md) - Edge detection and NMS algorithms
- [Geometry Library](../geometry/README.md) - Line representation and transformations
- [Image Processing Library](../imgproc/README.md) - Low-level image operations
- [Algorithm Library](../algorithm/README.md) - Parameter optimization and continuity optimization
- [Eval Library](../eval/README.md) - Performance measurement framework
- [Resources](../../resources/README.md) - Datasets, presets, and ground-truth data
- [LSD Examples](../../examples/lsd/README.md) - Demonstration programs
- [Line Analyzer App](../../apps/line_analyzer/README.md) - Interactive analysis tool
- [Main README](../../README.md) - Project overview
