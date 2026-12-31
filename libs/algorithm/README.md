# Algorithm Library

Post-processing, accuracy evaluation, and parameter optimization toolkit for
line segment detection pipelines. Provides merging, connecting, precision
refinement, ground truth handling, and automated hyperparameter search — all
usable from C++ and Python.

## Overview

The `algorithm` library sits on top of the detection modules (`lsd`, `lfd`,
`edge`) and offers reusable building blocks that are typically needed
**after** detection:

| Component | Header | Description |
|-----------|--------|-------------|
| **LineContinuityOptimizer** | `line_continuity.hpp` | Unified collinear merge + gradient-assisted gap bridging |
| **LineMerge** | `line_merge.hpp` | Merge collinear / near-collinear segments (legacy) |
| **LineConnect** | `line_connect.hpp` | Connect nearby segments via gradient evidence (legacy) |
| **AccuracyMeasure** | `accuracy_measure.hpp` | Precision, recall, F1, and sAP metrics |
| **CoverageMeasure** | `accuracy_measure.hpp` | Precision, recall and F1 by the length that lines share |
| **match_ground_truth** | `ground_truth_match.hpp` | Every line that matches a ground truth line, with its error values |
| **line_nfa_contrast / line_nfa_orientation** | `line_nfa.hpp` | Significance of each line as -log10 of its number of false alarms |
| **GroundTruthLoader** | `ground_truth.hpp` | Load / save ground truth in CSV format, and read untrusted text strictly |
| **ParamOptimizer** | `param_search.hpp` | Automated parameter search (grid + random) |
| **PrecisionOptimize** | `precision_optimize.hpp` | Sub-pixel line refinement (L-BFGS-B) |
| **ImageAnalyzer** | `image_analyzer.hpp` | Image property analysis (contrast, noise, edges) |
| **DetectorProfile** | `detector_profile.hpp` | Intuitive high-level parameter profiles for LSD detectors |

All code resides in the `lsfm` namespace. How the presets, the sliders and the coverage
score work: [detector presets](../../docs/concepts/detector-presets.md).

## Architecture

```
ValueManager (from libs/utility)
  ├── LineContinuityOptimizer<FT> — unified merge + gradient-assisted bridging
  ├── LineMerge<FT>           — merge collinear segments (legacy)
  ├── LineConnect<FT>         — gradient-guided connection (legacy)
  └── PrecisionOptimize       — L-BFGS-B sub-pixel optimization

AccuracyMeasure<FT>           — detection quality metrics
CoverageMeasure<FT>           — the same by shared length, for complete ground truth
match_ground_truth            — all lines within distance, angle and error of a truth line
GroundTruthLoader             — CSV I/O for ground truth segments, strict parsing of text

line_nfa_contrast             — significance by the weakest gradient on a line
line_nfa_orientation          — significance by the gradients that agree with its normal

SearchStrategy (abstract)
  ├── GridSearchStrategy      — exhaustive Cartesian product
  └── RandomSearchStrategy    — uniform random sampling

ParamOptimizer                — orchestrates search + evaluation

ImageAnalyzer                 — contrast/noise/edge/range analysis
ImageProperties               — measured image characteristics
ProfileHints                  — suggested slider values + adaptive factors

DetectorProfile               — 4 percentage sliders → detector parameters
  └── maps to all 9 LSD detectors (CC, CP, Burns, FBW, FGioi,
                                    EDLZ, EL, EP, HoughP)
```

`LineContinuityOptimizer`, `LineMerge`, `LineConnect`, and `PrecisionOptimize` extend `ValueManager`,
so their parameters can be read and set by name at runtime.  This is the
mechanism `ParamOptimizer` uses to inject configurations during search.

### Dependencies

| Dependency | Usage |
|------------|-------|
| `libs/geometry` | `LineSegment`, `Line`, `Vec2`, point helpers |
| `libs/edge` | `NfaBinom`'s binomial tail (line significance) |
| `libs/imgproc` | Interpolation and mean helpers (PrecisionOptimize) |
| `libs/utility` | `Value`, `ValueManager` |
| `libs/eval` | Performance task infrastructure |
| OpenCV | `cv::Mat`, gradient computation |
| LBFGS++ | L-BFGS-B optimization (PrecisionOptimize, through `LineOptimizer`); cppoptlib instead with `--//tools/bazel/features:cppoptlib=true` |

## Components

### LineContinuityOptimizer

Unified line segment continuity optimizer that combines collinear merging
with optional gradient-assisted gap bridging in a single iterative loop.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `max_dist` | 20 | Maximum endpoint distance (pixels) |
| `angle_error` | 5 | Maximum angle difference (degrees) |
| `distance_error` | 3 | Maximum perpendicular distance (pixels) |
| `parallel_error` | 10 | Maximum parallel gap for pure geometry (pixels) |
| `merge_type` | `STANDARD` | `STANDARD` (furthest endpoints) or `AVG` (average positions) |
| `accuracy` | 2 | Gradient sampling step (pixels, variant 2 only) |
| `threshold` | 10 | Minimum average gradient magnitude (variant 2 only) |

Two variants share the same class and geometric constraint checks:

**Variant 1 — geometry-only** (`optimize(input, output)`):
Merges pairs that pass all four checks (angle, endpoint distance,
perpendicular distance, parallel gap). Joins what `LineMerge` joins.

**Variant 2 — gradient-assisted** (`optimize(input, output, magnitude)`):
Same loop, but adds a second acceptance path: when a pair passes the
angle, endpoint distance, and perpendicular distance checks yet the
parallel gap exceeds `parallel_error`, the pair can still be merged if
gradient evidence along the connecting path meets `threshold`. This
allows bridging larger gaps without giving up the geometric safeguards
that prevent the aggressive false connections of standalone `LineConnect`.

#### Joined Lines

A joined line's normal points to the side of the first line's normal (a dot
product of 0 or more), so the gradient side of a detected line survives joining.
`LineMerge` takes it from the order of the end points instead.

#### Candidate Search

The result is that of comparing every pair of lines in their order. Only lines
with end points within `max_dist` of each other can join, so a grid over the end
points, built once per pass, leaves the others out: 10,000 short lines scattered
over 1000 x 1000 pixels take 0.25 s instead of 8 s with every pair compared (an
optimized build). A `max_dist` as large as the lines' extent compares every pair
again.

#### Decision Flow

```
  for each pair (A, B):

      angle_diff > angle_error?          → skip
      endpoint_dist > max_dist?          → skip
      perpendicular_dist > distance_error? → skip

      parallel_gap ≤ parallel_error?     → MERGE (geometry path)

      gradient enabled?
        avg_gradient ≥ threshold?        → MERGE (gradient path)
        otherwise                        → skip
```

> **GUI:** The [Continuity Optimizer](../../apps/line_analyzer/extensions/continuity_optimizer/README.md) panel in the Line Analyzer app provides an interactive UI for this algorithm.

```cpp
#include <algorithm/line_continuity.hpp>

// Variant 1: geometry-only merge
lsfm::LineContinuityOptimizer<double> opt(/*max_dist=*/20, /*angle_error=*/5,
                                          /*dist_error=*/3, /*parallel_error=*/10);
std::vector<lsfm::LineSegment<double>> output;
opt.optimize(input_segments, output);

// Variant 2: gradient-assisted merge
lsfm::LineContinuityOptimizer<double> opt2(/*max_dist=*/20, /*angle_error=*/5,
                                           /*dist_error=*/3, /*parallel_error=*/10,
                                           lsfm::ContinuityMergeType::STANDARD,
                                           /*accuracy=*/2, /*threshold=*/10);
std::vector<lsfm::LineSegment<double>> output2;
opt2.optimize(input_segments, output2, gradient_magnitude);
```

### LineMerge (legacy)

Iteratively merges pairs of line segments that satisfy four proximity
criteria simultaneously:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `max_dist` | 20 | Maximum endpoint distance (pixels) |
| `angle_error` | 5 | Maximum angle difference (degrees) |
| `distance_error` | 3 | Maximum perpendicular distance (pixels) |
| `parallel_error` | 10 | Maximum parallel gap (pixels) |
| `merge_type` | `STANDARD` | `STANDARD` (furthest endpoints) or `AVG` (average positions) |

#### Merge Criteria Illustrated

Two segments A and B are merged when **all four** criteria pass:

```
  1. Endpoint distance ≤ max_dist (smallest of 4 endpoint pairs)

        max_dist
       |<------->|
  A ===●          ●=== B

  2. Angle difference ≤ angle_error (in degrees, 0–90° range)

                     ╱ B
  A ══════════      ╱
              α° ──╱       α must be ≤ angle_error

  3. Perpendicular distance ≤ distance_error
     (midpoint of B projected onto line through A)

  A ════════════════════
                  |
           d⊥     |  ← perpendicular distance
                  |
             ●────── midpoint of B
        B ═══════════

  4. Parallel gap ≤ parallel_error
     (projection of all endpoints onto A's direction)

  A ══════════                 B ══════
             |<── gap ──>|
  gap = 0 if segments overlap along the direction.
```

The process repeats until convergence (no more merges possible).

> **GUI:** The [Continuity Optimizer](../../apps/line_analyzer/extensions/continuity_optimizer/README.md) panel in the Line Analyzer app provides an interactive UI for this algorithm.

```cpp
#include <algorithm/line_merge.hpp>

lsfm::LineMerge<double> merger(/*max_dist=*/20, /*angle_error=*/5,
                               /*dist_error=*/3, /*parallel_error=*/10);

std::vector<lsfm::LineSegment<double>> output;
merger.merge_lines(input_segments, output);
```

### LineConnect (legacy)

Joins two segments of one line across a gap when the gradient magnitude in the
gap is strong enough.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `max_radius` | 15 | Maximum endpoint distance to consider (pixels) |
| `accuracy` | 2 | Sampling step along the connecting path (pixels) |
| `threshold` | 10 | Minimum average gradient magnitude |
| `max_angle` | 0 | Maximum angle difference in degrees (0 = disabled) |
| `max_distance` | 1 | Maximum distance of an endpoint from the joined line (pixels) |

Two segments qualify if their nearest endpoints are at most `max_radius` apart and
all four endpoints lie within `max_distance` of the line through the two that are
farthest apart. Of those, the pair with the highest gradient response between the
nearest endpoints above the threshold is joined. The new segment spans the two
farthest endpoints and runs the way of the longer segment.

#### Connection Process Illustrated

```
  A ════●              ●════ B
        |              |
        |<── radius ──>|    (must be ≤ max_radius)
        |              |
        ○──○──○──○──○──○    gradient samples (every `accuracy` px)
              ↓
  avg(samples) ≥ threshold  → connect!

  Before:  A ●════●         ●════● B
  After:   A ●════════════════════● B   (one segment)
```

> **GUI:** The [Continuity Optimizer](../../apps/line_analyzer/extensions/continuity_optimizer/README.md) panel in the Line Analyzer app provides an interactive UI for this algorithm.

```cpp
#include <algorithm/line_connect.hpp>

lsfm::LineConnect<double> connector(/*max_radius=*/15,
                                    /*accuracy=*/2,
                                    /*threshold=*/10);

std::vector<lsfm::LineSegment<double>> output;
connector.connect_lines(input_segments, output, gradient_magnitude);

// Alternatively, let it compute the magnitude from the source image:
cv::Mat magnitude;
connector.connect_lines(input_segments, output, grayscale_src, magnitude);
```

### AccuracyMeasure

Computes standard detection quality metrics by matching detected segments
to ground truth using endpoint distance.

A detected segment matches a ground truth segment when the minimum of
the two endpoint-to-endpoint distance averages (forward and reversed) is
below the threshold.

```
  GT:  A ●════════════● B

  Det: C ●═══════════● D     avg(dist(A,C) + dist(B,D)) ≤ threshold → TP
       E ●══════● F                                    dist > threshold → FP
                                                     GT not matched → FN
```

> **GUI:** The [Accuracy Measure](../../apps/line_analyzer/extensions/accuracy/README.md) and [GT Inspector](../../apps/line_analyzer/extensions/ground_truth_inspector/README.md) panels in the Line Analyzer app provide interactive UIs for accuracy evaluation.

```cpp
#include <algorithm/accuracy_measure.hpp>

lsfm::AccuracyMeasure<double> measure(/*threshold=*/5.0);
lsfm::AccuracyResult result = measure.evaluate(detected, ground_truth);

std::cout << "Precision: " << result.precision << "\n"
          << "Recall:    " << result.recall    << "\n"
          << "F1:        " << result.f1        << "\n"
          << "TP=" << result.true_positives
          << " FP=" << result.false_positives
          << " FN=" << result.false_negatives  << "\n";
```

**Matched pairs:** `match` names the pairs `evaluate` counts, one to one and
the nearest first, as indices of a detected and a ground truth segment:

```cpp
for (const auto& [detection, truth] : measure.match(detected, ground_truth))
  std::cout << detection << " -> " << truth << "\n";
```

**Structural AP (sAP):**

```cpp
double sap = measure.structural_ap(detected, ground_truth,
                                   /*thresholds=*/{5, 10, 15});
```

Averages F1 across multiple distance thresholds in one call.

### CoverageMeasure

Computes precision, recall and F1 by length instead of by segment. A piece of a
segment is covered if a segment of the other set runs beside it, by default within
2 px and 10 degrees:

- **precision** is the covered share of the detected length,
- **recall** is the covered share of the ground truth length.

```
  GT:  ════════════════════
  Det: ───────    ─────────────      found: 16 of 20 → recall 0.8
                                     right: 16 of 20 → precision 0.8
```

`AccuracyMeasure` counts a line found in two pieces as one miss and two errors, here
it counts for what the pieces cover. Use it only with ground truth that marks every
line, such as `york_urban_lines_gt.csv`
([Resources](../../resources/README.md#every-line-of-york-urban)): where only the main
lines are marked, all others a detector finds count as wrong. A line found twice is
not punished, so look at the number of segments as well.

```cpp
lsfm::CoverageMeasure<double> measure(/*max_distance=*/2.0, /*max_angle=*/10.0);
lsfm::CoverageResult result = measure.evaluate(detected, ground_truth);

std::cout << result.precision << " " << result.recall << " " << result.f1 << "\n"
          << result.truth_covered << " of " << result.truth_length << " px found\n";
```

`ParamOptimizer::set_measure(OptimMeasure::COVERAGE)` makes a parameter search use it.

### Matching lines with ground truth

`compare_to_truth(truth, line)` gives the values of one pair, and
`match_ground_truth(truth, lines, criteria, max_matches)` all matches, ordered by
truth line and then by line. The Line Analyzer's
[GT Inspector](../../apps/line_analyzer/extensions/ground_truth_inspector/README.md)
shows them. Unlike `AccuracyMeasure` it does not pair one to one: every line that
passes the set checks matches.

| Value | Meaning |
|-------|---------|
| `error` | Mean distance of the two end points to the infinite truth line; for a line that crosses it, the distances are weighted by the lengths of the two parts and halved. Not a number if both ends project onto the crossing point, as for a perpendicular line across the truth line; such a value fails the error check |
| `angle_diff` | Angle between the two orientations in degrees, 0 to 90, whichever way the lines point |
| `length_diff` | Length of the truth line minus length of the line |
| `dist_start`, `dist_end` | Distance of the line's end points to the infinite truth line; signed by `compare_to_truth`, absolute in a match |

| Criterion | Default | A line passes when |
|-----------|---------|--------------------|
| `max_distance` | 1.5 | both end distances are at most this (pixels) |
| `max_angle` | 4 | `angle_diff` is at most this (degrees) |
| `max_error` | 1 | `error` is at most this (pixels) |

An unset criterion is left out. More than `max_matches` matches throw
`std::length_error`.

```cpp
#include <algorithm/ground_truth_match.hpp>

lsfm::GroundTruthCriteria criteria;  // 1.5 px, 4 degrees, error 1
criteria.max_angle.reset();          // leave the angle out
for (const auto& match : lsfm::match_ground_truth(ground_truth, detected, criteria))
  std::cout << match.truth << " " << match.line << " " << match.values.error << "\n";
```

### Line significance (NFA)

Two functions give every line segment the value -log10(NFA), the number of
false alarms being how often a line at least that good would turn up by chance.
Higher is more significant; 0 means one false alarm is expected. Both rasterize
a line with `cv::LineIterator` between its end points, rounded and clamped to the
image, and give -1 for a line of fewer than two pixels.

| Function | Needs | Value |
|----------|-------|-------|
| `line_nfa_contrast(lines, magnitude)` | Gradient magnitude | -log10(Nl * H(u)^l) |
| `line_nfa_orientation(lines, gx, gy, tau=22.5, p=0.125)` | Gradient components | -log10(NT * B(n, k, p)) |

- **Contrast:** u is the smallest magnitude along the l pixels of the line, H(u)
  the share of pixels of at least u among the non-zero ones, and Nl the sum of
  n * (n - 1) / 2 over all lines given, so a value depends on the whole set. An
  image without a non-zero pixel gives -1.
- **Orientation:** k of the n pixels have a gradient within `tau` degrees of the
  line's gradient angle, so the side of the normal counts; a pixel without a
  gradient is not aligned. B is the binomial tail, NT = (width * height)^2.

Images have one channel of 8U, 16S, 32S, 32F or 64F values. An empty image,
sizes that differ, a value or line end that is not finite, `tau` of 0 or less and
`p` outside (0, 1) throw `std::invalid_argument` (`ValueError` in Python). The
logarithms are taken term by term, so long lines and large sets stay finite.

```cpp
#include <algorithm/line_nfa.hpp>

std::vector<double> contrast = lsfm::line_nfa_contrast(segments, magnitude);
std::vector<double> orientation = lsfm::line_nfa_orientation(segments, gx, gy);
```

```python
import le_algorithm as alg

values = alg.line_nfa_contrast(lines, magnitude)  # lines: LineSegment_f64
kept = [line for line, value in zip(lines, values) if value >= 0]
```

### GroundTruthLoader

Reads and writes ground truth annotations in a simple CSV format:

```
image_name,x1,y1,x2,y2
img001.png,10,20,100,20
img001.png,50,10,50,90
img002.png,0,0,200,200
```

Segments are grouped by image name automatically.

```cpp
#include <algorithm/ground_truth.hpp>

// Load
auto entries = lsfm::GroundTruthLoader::load_csv("ground_truth.csv");

// Create programmatically
auto entry = lsfm::GroundTruthLoader::make_entry("test.png", segments);

// Save
lsfm::GroundTruthLoader::save_csv("output.csv", entries);
```

`load_csv` is for files of a trusted source: it skips what it cannot read.

#### Text of Unknown Origin

`parse(text, limits)` reads a whole file held in memory, such as an upload, and
refuses all of it with `std::invalid_argument`, naming the line, at the first
fault. The first line sets the format:

| Fields | Header | Result |
|--------|--------|--------|
| `image_name,x1,y1,x2,y2` | that line, or none | one entry per image name, in the order of first appearance |
| `x1,y1,x2,y2` | none | one entry with an empty name |

Lines end with LF or CRLF; empty lines and a UTF-8 byte order mark are skipped.
Refused are a missing or extra field, anything around a number (white space, a
plus sign, quotes), a number that is not finite or out of range, a segment
without length, a control character, and a name that is empty or not UTF-8.

| Limit (`GroundTruthLimits`) | What it bounds |
|-----------------------------|----------------|
| `max_bytes` | size of the text |
| `max_images` | number of image names |
| `max_segments` | segments of all images together |
| `max_segments_per_image` | segments of one image |
| `max_line_bytes` | length of one line, without its end |
| `max_name_bytes` | length of an image name |
| `max_coordinate` | magnitude of a coordinate |

The defaults are on the members in
[`ground_truth.hpp`](include/algorithm/ground_truth.hpp).

`parse(text, normalized, rows, limits)` reads normalized coordinates and maps
them onto an image of `rows` rows, as the GT Inspector does:

```
x' = image_width * x / reduced_scale - offset / reduced_scale
y' = rows - image_height * y / reduced_scale - offset / reduced_scale
```

The defaults of `NormalizedGroundTruth` are on its members in the same header.
The mapped coordinates have to keep `max_coordinate` as well.

```cpp
auto entries = lsfm::GroundTruthLoader::parse(text);
auto mapped = lsfm::GroundTruthLoader::parse(text, lsfm::NormalizedGroundTruth{}, image.rows);
```

### ParamOptimizer

Orchestrates a parameter search by:

1. Generating candidate configurations via a `SearchStrategy`.
2. Running a user-supplied detection function with each configuration.
3. Evaluating the output against ground truth using `AccuracyMeasure`.
4. Tracking the best result and optionally reporting progress.

```cpp
#include <algorithm/param_search.hpp>
#include <lsd/lsd_fgioi.hpp>

// 1. Define the search space
lsfm::SearchSpace space = {
    lsfm::ParamRange("quant_error", 1.0, 4.0, 0.5),
    lsfm::ParamRange("angle_th", 15.0, 30.0, 5.0),
    lsfm::ParamRange::make_int("min_length", 5, 30, 5),
    lsfm::ParamRange::make_bool("refine"),
};

// 2. Define the detection callback
auto detect_fn = [&](const cv::Mat& src,
                     const lsfm::ParamConfig& params)
    -> std::vector<lsfm::LineSegment<double>> {
  lsfm::LsdFGioi<double> lsd;
  lsd.value(params);   // inject parameters via ValueManager
  lsd.detect(src);
  return lsd.lineSegments();
};

// 3. Prepare images and ground truth
auto gt = lsfm::GroundTruthLoader::load_csv("ground_truth.csv");
std::vector<std::pair<std::string, cv::Mat>> images = { ... };

// 4. Run optimization
lsfm::ParamOptimizer optimizer(lsfm::OptimMetric::F1,
                               /*match_threshold=*/5.0,
                               /*verbose=*/true);
lsfm::GridSearchStrategy strategy;

lsfm::SearchResult result = optimizer.optimize(
    strategy, space, images, gt, detect_fn,
    [](int step, int total, double best) -> bool {
      std::cout << step << "/" << total << " best=" << best << "\n";
      return true;  // return false to cancel
    });

std::cout << "Best F1: " << result.best_score << "\n";
for (const auto& p : result.best_params)
  std::cout << "  " << p.name << " = " << p.value << "\n";
```

#### Search Strategies

| Strategy | Class | Description |
|----------|-------|-------------|
| **Grid** | `GridSearchStrategy` | Exhaustive Cartesian product of all grid points |
| **Random** | `RandomSearchStrategy` | Uniform random sampling with optional seed |

```cpp
lsfm::GridSearchStrategy   grid;
lsfm::RandomSearchStrategy random(/*n_samples=*/200, /*seed=*/42);
```

#### ParamRange Types

| Factory | Type | Example |
|---------|------|---------|
| Constructor | `FLOAT` | `ParamRange("alpha", 0.1, 2.0, 0.1)` |
| `make_int` | `INT` | `ParamRange::make_int("k", 3, 15, 2)` |
| `make_bool` | `BOOL` | `ParamRange::make_bool("refine")` |

#### Result Inspection

```cpp
// Top 5 configurations
auto top5 = result.top_n(5);
for (const auto& r : top5)
  std::cout << r.score << "\n";

// Full result list (sorted by score descending)
result.sort_by_score();
```

### PrecisionOptimize

Sub-pixel refinement of line segment positions using gradient-based
numerical optimization over orthogonal shift and rotation within a box (L-BFGS-B by default;
BFGS and CG with the cppoptlib solver).

Searches over orthogonal translation and rotation to maximize the
mean gradient response along the segment.

```
  Search space (2 degrees of freedom):

       ←── d (orthogonal offset, ±pixels) ──→

              ╱  r (rotation, ±degrees)
       ●═════╱══════════●
             ╱
            ╱
       ●══════════════════●   ← optimized position (max gradient)
```

> **GUI:** The [Precision Optimizer](../../apps/line_analyzer/extensions/precision_optimizer/README.md) and [3D Profile Plot](../../apps/line_analyzer/extensions/3d_profile_plot/README.md) panels in the Line Analyzer app provide interactive UIs for this algorithm.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `search_range_d` | 1.0 | Orthogonal search range (pixels) |
| `search_range_r` | 1.0 | Rotation search range (degrees) |
| `interpolation` | `BILINEAR` | `NEAREST` / `NEAREST_ROUND` / `BILINEAR` / `BICUBIC` |
| `search_strategy` | `BFGS` | 0 = BFGS, 1 = L-BFGS-B, 2 = CG; BFGS and CG need the cppoptlib build, otherwise every value runs L-BFGS-B |
| `stop_strategy` | `DELTA` | `DELTA` / `GRAD_NORM` |
| `stop_delta` | 1e-7 | Stop criterion threshold |
| `max_iterations` | 0 | Maximum iterations (0 = unlimited) |
| `derivative_precision` | 1e-7 | Numerical derivative delta |
| `mean_param` | 1.0 | Distance between two samples in pixels, or with `use_sampled` the number of samples along the line |
| `use_sampled` | false | Take a fixed number of samples; set `mean_param` to it, 20 for example |
| `use_fast` | false | Use fast interpolation |

Setting a name that is not in this table throws `std::invalid_argument`.

```cpp
#include <algorithm/precision_optimize.hpp>

lsfm::PrecisionOptimize optimizer;
optimizer.value("search_strategy", 0);  // BFGS (cppoptlib build)
optimizer.value("interpolation", 2);    // bilinear

// Optimize in place
auto mean_magnitudes = optimizer.optimize_all(gradient_magnitude, segments);

// Or produce a refined copy
std::vector<lsfm::LineSegment<double>> refined;
auto refined_magnitudes = optimizer.optimize_copy(gradient_magnitude, segments, refined);
```

#### Quality Surface

`surface(magnitude, line, shift_samples, rotation_samples)` shows why a line is
where the optimizer puts it: the mean magnitude it maximizes, on a grid over
`search_range_d` (columns) and `search_range_r` (rows), both ends included, with
the same interpolation and sampling. A cell is the line shifted along its normal
and then rotated about its center; a line without a sample in the image reads as
0. The result also has the value at the line (the middle cell for an odd number
of samples) and the shift, rotation in degrees and value the optimizer finds from
there. At least 2 samples each and a `CV_32FC1` or `CV_32SC1` magnitude, or it
throws `std::invalid_argument`. The rows are computed with `cv::parallel_for_`.

```cpp
optimizer.value("search_range_d", 2.0);
const auto surface = optimizer.surface(gradient_magnitude, segments[0], 41, 41);
const double middle = surface.values.at<double>(20, 20);  // == surface.value
```

### ImageAnalyzer

Analyzes an image to extract measurable properties (contrast, noise level,
edge density, dynamic range), all normalized to [0, 1]. These properties
can be used to suggest adaptive detector profile slider values via
`suggest_profile()`.

The analyzer accepts both grayscale and color images (auto-converted
to 8-bit grayscale internally).

> **GUI:** The [Image Analyzer](../../apps/line_analyzer/extensions/image_analyzer/README.md) panel in the Line Analyzer app provides an interactive UI for this analysis.

#### Measured Properties (`ImageProperties`)

| Property | Range | Derived From | Description |
|----------|-------|--------------|-------------|
| `contrast` | 0–1 | `meanStdDev` | Normalized intensity standard deviation. 0 = flat/uniform, 1 = maximum contrast. |
| `noise_level` | 0–1 | MAD of Laplacian | Robust noise estimate (Immerkær method). 0 = noise-free, 1 = very noisy. |
| `edge_density` | 0–1 | Sobel threshold | Fraction of strong-gradient pixels. 0 = no edges, 1 = edges everywhere. |
| `dynamic_range` | 0–1 | Histogram percentiles | Spread between 5th–95th percentile. 0 = narrow, 1 = full range. |

#### Profile Hints

`ImageProperties::suggest_profile()` returns a `ProfileHints` struct
with heuristic slider suggestions and adaptive scaling factors. An image with
the properties of a usual photo, as in York Urban and Wireframe, gets 50 for every
slider and 1 for both factors, which are the tuned presets. Only what lies
outside the usual range moves them:

| Field | Range | Derivation Logic |
|-------|-------|------------------|
| `detail` | 10–90 | Decreases with noise |
| `gap_tolerance` | 10–90 | Increases with noise, decreases with edge density |
| `min_length` | 10–90 | Increases with noise and edge density |
| `precision` | 10–90 | Increases with dynamic range, decreases with noise |
| `contrast_factor` | 0.1–2.0 | <1 for low-contrast images (lowers thresholds, as their gradients are weak) |
| `noise_factor` | 0.5–2.0 | >1 for noisy images (raises thresholds) |

#### Usage

```cpp
#include <algorithm/image_analyzer.hpp>

cv::Mat img = cv::imread("photo.png", cv::IMREAD_GRAYSCALE);
lsfm::ImageProperties props = lsfm::ImageAnalyzer::analyze(img);

std::cout << "Contrast:      " << props.contrast      << "\n"
          << "Noise level:   " << props.noise_level    << "\n"
          << "Edge density:  " << props.edge_density   << "\n"
          << "Dynamic range: " << props.dynamic_range  << "\n";

// Get suggested profile sliders based on image analysis
lsfm::ProfileHints hints = props.suggest_profile();
std::cout << "Suggested detail:    " << hints.detail         << "%\n"
          << "Suggested gap_tol:   " << hints.gap_tolerance  << "%\n"
          << "Suggested min_len:   " << hints.min_length     << "%\n"
          << "Suggested precision: " << hints.precision      << "%\n"
          << "Contrast factor:     " << hints.contrast_factor << "\n"
          << "Noise factor:        " << hints.noise_factor    << "\n";
```

### DetectorProfile

Translates 4 intuitive percentage sliders into concrete detector parameters
for all 9 supported LSD detectors.  This abstraction lets users control
detection behavior without knowing the internal parameter names of each
algorithm.

> **GUI:** The [Detector Profile](../../apps/line_analyzer/extensions/detector_profile/README.md) panel in the Line Analyzer app provides an interactive UI with sliders for this algorithm.

#### Slider Semantics

| Slider | Range | Low (0%) | High (100%) |
|------|-------|----------|-------------|
| `detail` | 0–100 | Coarse / salient edges only | Fine details included |
| `gap_tolerance` | 0–100 | No gaps allowed — strict chaining | Very tolerant of gaps |
| `min_length` | 0–100 | Keep all segments (even tiny) | Long segments only |
| `precision` | 0–100 | Rough / fast | Sub-pixel accurate |

#### Adaptive Scaling Factors

When constructed `from_image()` or `from_hints()`, the profile carries
two multiplicative factors that modulate the parameter translation:

| Factor | Range | Effect |
|--------|-------|--------|
| `contrast_factor` | 0.1–2.0 | Scales threshold-like parameters. <1 for low-contrast images. |
| `noise_factor` | 0.5–2.0 | Scales threshold-like parameters. >1 for noisy images. |

These factors are multiplied into threshold / gradient parameters during
`to_params()` so that the same slider settings produce adapted behavior
on different image types.

#### How the Slider Mapping Works

Each of the 9 detectors has its own mapping function (`map_lsd_cc()`, etc.)
that translates the 4 human-readable sliders to a `ParamConfig` vector:

1. With all sliders at 50, a detector gets its "balanced" preset of
   `resources/presets/lsd_presets.json`, the best F1 of a search on York Urban with
   every line marked.
   Parameters the preset does not name keep the detector's default there.
2. From there, each slider moves its parameters toward one value at 0 and
   another one at 100, thresholds in logarithmic steps (e.g., `detail 0%→50%→100%`
   maps `quant_error 8.8→6.5→3.3` for LsdFGioi). At `detail` 0 they are about those
   of the "fast" preset, at 100 about half of those in the middle.
3. Threshold-related parameters are multiplied by the combined adaptive
   factor `contrast_factor * noise_factor`.
4. The resulting `ParamConfig` can be injected into a detector via
   `ValueManager::value()`.

#### Supported Detectors

| DetectorId | Name | Key Mapped Parameters |
|-----------|------|----------------------|
| `LSD_CC` | LsdCC | `nms_th_low`, `nms_th_high`, `edge_min_pixels`, `edge_max_gap`, `split_error_distance` |
| `LSD_CP` | LsdCP | `nms_th_low`, `nms_th_high`, `edge_min_pixels`, `edge_max_gap`, `split_error_distance`, `edge_pattern_tolerance` |
| `LSD_BURNS` | LsdBurns | `nms_th_low`, `nms_th_high`, `edge_min_pixels`, `edge_partitions` |
| `LSD_FBW` | LsdFBW | `nms_th_low`, `nms_th_high`, `edge_min_pixels`, `angle_th` |
| `LSD_FGIOI` | LsdFGioi | `quant_error`, `log_eps`, `angle_th`, `density_th`, `bins` |
| `LSD_EDLZ` | LsdEDLZ | `grad_th`, `anchor_th`, `scan_int`, `min_len`, `fit_error`, `validate` |
| `LSD_EL` | LsdEL | `nms_th_low`, `nms_th_high`, `edge_min_pixels`, `edge_max_gap`, `split_error_distance`, `split_min_length`, `nfa_precision` |
| `LSD_EP` | LsdEP | `nms_th_low`, `nms_th_high`, `edge_min_pixels`, `edge_max_gap`, `split_error_distance`, `split_min_length`, `edge_pat_tol` |
| `LSD_HOUGHP` | LsdHoughP | `nms_th_low`, `nms_th_high`, `hough_rho`, `hough_theta`, `hough_vote_th`, `edge_min_len`, `edge_max_gap` |

#### Usage

```cpp
#include <algorithm/detector_profile.hpp>
#include <lsd/lsd_cc.hpp>

// Option 1: Manual slider values
lsfm::DetectorProfile profile(/*detail=*/70, /*gap_tolerance=*/30,
                               /*min_length=*/50, /*precision=*/80);

// Option 2: Image-adaptive (analyze + suggest + translate)
auto adaptive = lsfm::DetectorProfile::from_image(image);

// Generate concrete parameters for a specific detector
auto params = profile.to_params(lsfm::DetectorId::LSD_CC);

// Apply directly to a detector instance
lsfm::LsdCC<double> detector;
profile.apply(detector, lsfm::DetectorId::LSD_CC);
detector.detect(image);

// Inspect generated parameters
for (const auto& p : params)
    std::cout << p.name << " = " << p.value << "\n";

// List supported detectors
auto names = lsfm::DetectorProfile::supported_detectors();
// -> {"LsdCC", "LsdCP", "LsdBurns", "LsdFBW", "LsdFGioi",
//     "LsdEDLZ", "LsdEL", "LsdEP", "LsdHoughP"}
```

#### End-to-End Workflow

The typical image-adaptive workflow is:

```cpp
#include <algorithm/detector_profile.hpp>
#include <algorithm/image_analyzer.hpp>
#include <lsd/lsd_edlz.hpp>
#include <lsd/lsd_fgioi.hpp>

// 1. Analyze the image
auto props = lsfm::ImageAnalyzer::analyze(image);

// 2. Get suggested sliders + adaptive factors
auto hints = props.suggest_profile();

// 3. Create profile (carries factors automatically)
auto profile = lsfm::DetectorProfile::from_hints(hints);

// 4. (Optional) Override individual sliders
profile.set_detail(80);  // user wants more detail

// 5. Apply to any number of detectors
lsfm::LsdFGioi<double> fgioi;
profile.apply(fgioi, lsfm::DetectorId::LSD_FGIOI);
fgioi.detect(image);

lsfm::LsdEDLZ<double> edlz;
profile.apply(edlz, lsfm::DetectorId::LSD_EDLZ);
edlz.detect(image);
```

## Python Bindings (`le_algorithm`)

The library is fully exposed to Python via pybind11.  All classes in the
table above have Python counterparts in the `le_algorithm` module.

> **Note:** The default type suffix is empty for **double** precision and
> `_f32` for **float** precision (matching the `le_geometry` convention
> where `LineSegment_f64` = double).

### Installation

```python
import le_algorithm
import le_geometry
```

Or via the umbrella package:

```python
from lsfm import le_algorithm, le_geometry
```

### Quick Start

```python
import numpy as np
import le_algorithm as alg
import le_geometry as geo

# --- Merging ---
merger = alg.LineMerge(max_dist=20, angle_error=10, distance_error=3, parallel_error=15)
segments = [
    geo.LineSegment_f64.from_endpoints(0, 0, 10, 0),
    geo.LineSegment_f64.from_endpoints(12, 0, 22, 0),
]
merged = merger.merge_lines(segments)  # -> 1 segment

# --- Accuracy ---
measure = alg.AccuracyMeasure(threshold=5.0)
result = measure.evaluate(detected, ground_truth)
print(f"F1={result.f1:.3f}  P={result.precision:.3f}  R={result.recall:.3f}")

# --- Ground truth ---
entry = alg.GroundTruthLoader.make_entry("img.png", segments)
# alg.GroundTruthLoader.save_csv("gt.csv", [entry])
# entries = alg.GroundTruthLoader.load_csv("gt.csv")

# --- Image analysis + Detector profiles ---
# Analyze image properties
img = np.random.randint(0, 255, (480, 640), dtype=np.uint8)
props = alg.ImageAnalyzer.analyze(img)
print(f"Contrast={props.contrast:.2f}, Noise={props.noise_level:.2f}")

# Suggest adaptive profile sliders
hints = props.suggest_profile()
print(f"Suggested detail: {hints.detail:.0f}%")

# Create detector profile (manual or image-adaptive)
profile = alg.DetectorProfile(detail=70, gap_tolerance=30,
                              min_length=50, precision=80)
# or: profile = alg.DetectorProfile.from_image(img)

# Generate detector-specific parameters
params = profile.to_params(alg.DetectorId.LSD_CC)       # by enum
params = profile.to_params_by_name("LsdFGioi")           # by name
for p in params:
    print(f"  {p['name']} = {p['value']}")

# --- Parameter optimization ---
space = [alg.ParamRange("sensitivity", 0.0, 1.0, 0.1)]
strategy = alg.GridSearchStrategy()

def detect_fn(src, params):
    """params is a list of {'name': str, 'value': float|int|bool} dicts."""
    sensitivity = float(params[0]["value"])
    # ... run detector with this sensitivity ...
    return detected_segments

optimizer = alg.ParamOptimizer(metric=alg.OptimMetric.F1, match_threshold=5.0)
result = optimizer.optimize(strategy, space, images, ground_truth, detect_fn)
print(f"Best F1: {result.best_score}")
print(f"Best params: {result.best_params}")
```

### Parameter Passing Convention

In Python, parameter configurations are represented as **lists of dicts**
rather than C++ `ValueManager::NameValuePair` objects.  Each dict has two
keys:

```python
{"name": "quant_error", "value": 2.5}
```

This applies to:

- The `params` argument passed to `detect_fn` in `ParamOptimizer.optimize()`
- The `best_params` property of `SearchResult`
- The `params` property of `EvalResult`
- The return value of `GridSearchStrategy.generate()` and
  `RandomSearchStrategy.generate()`

### API Reference

#### Classes

| Python Class | C++ Class | Suffix |
|-------------|-----------|--------|
| `LineMerge` | `LineMerge<double>` | (default) |
| `LineMerge_f32` | `LineMerge<float>` | `_f32` |
| `LineConnect` | `LineConnect<double>` | (default) |
| `LineConnect_f32` | `LineConnect<float>` | `_f32` |
| `AccuracyMeasure` | `AccuracyMeasure<double>` | (default) |
| `AccuracyMeasure_f32` | `AccuracyMeasure<float>` | `_f32` |
| `GroundTruthEntry` | `GroundTruthEntry` | — |
| `GroundTruthLoader` | `GroundTruthLoader` | — |
| `ParamRange` | `ParamRange` | — |
| `GridSearchStrategy` | `GridSearchStrategy` | — |
| `RandomSearchStrategy` | `RandomSearchStrategy` | — |
| `ParamOptimizer` | `ParamOptimizer` | — |
| `CoverageMeasure` | `CoverageMeasure<double>` | (default) |
| `CoverageMeasure_f32` | `CoverageMeasure<float>` | `_f32` |
| `AccuracyResult` | `AccuracyResult` | — |
| `CoverageResult` | `CoverageResult` | — |
| `EvalResult` | `EvalResult` | — |
| `SearchResult` | `SearchResult` | — |
| `ImageProperties` | `ImageProperties` | — |
| `ProfileHints` | `ProfileHints` | — |
| `ImageAnalyzer` | `ImageAnalyzer` | — |
| `DetectorProfile` | `DetectorProfile` | — |

#### Enums

| Python Enum | Values |
|-------------|--------|
| `MergeType` | `STANDARD`, `AVG` |
| `OptimMetric` | `F1`, `PRECISION`, `RECALL` |
| `DetectorId` | `LSD_CC`, `LSD_CP`, `LSD_BURNS`, `LSD_FBW`, `LSD_FGIOI`, `LSD_EDLZ`, `LSD_EL`, `LSD_EP`, `LSD_HOUGHP` |

## Build

### Bazel (primary)

```bash
# Build library
bazel build //libs/algorithm:lib_algorithm

# Run C++ tests
bazel test //libs/algorithm:test_algorithm
bazel test //libs/algorithm:test_detector_profile

# Build Python module
bazel build //libs/algorithm/python:le_algorithm

# Run Python tests
bazel test //libs/algorithm/python:test_le_algorithm

# Build everything
bazel build //libs/algorithm/...

# Test everything
bazel test //libs/algorithm/...
```

## Directory Structure

```
libs/algorithm/
├── BUILD.bazel                              # Bazel build (project_cc_* macros)
├── README.md                                # This file
├── include/algorithm/
│   ├── accuracy_measure.hpp                 # AccuracyMeasure, CoverageMeasure and their results
│   ├── detector_profile.hpp                 # DetectorProfile, DetectorId
│   ├── ground_truth.hpp                     # GroundTruthEntry, GroundTruthLoader
│   ├── image_analyzer.hpp                   # ImageAnalyzer, ImageProperties, ProfileHints
│   ├── line_connect.hpp                     # LineConnect (legacy)
│   ├── line_continuity.hpp                  # LineContinuityOptimizer
│   ├── line_merge.hpp                       # LineMerge, MergeType (legacy)
│   ├── param_search.hpp                     # ParamOptimizer, SearchResult, EvalResult
│   ├── precision_optimize.hpp               # PrecisionOptimize
│   └── search_strategy.hpp                  # ParamRange, SearchStrategy, Grid, Random
├── python/
│   ├── BUILD.bazel                          # Bazel build (pybind module + py_test)
│   ├── src/
│   │   ├── algorithm_binding.hpp            # Binding declarations
│   │   ├── algorithm_binding.cpp            # Binding implementations
│   │   └── module_le_algorithm.cpp          # PYBIND11_MODULE entry point
│   └── tests/
│       └── test_le_algorithm.py             # Python integration tests
├── src/
│   ├── detector_profile.cpp                 # DetectorProfile per-detector mapping
│   └── image_analyzer.cpp                   # ImageAnalyzer analysis implementation
└── tests/
    ├── test_algorithm.cpp                   # C++ unit tests (LineMerge, Connect, etc.)
    └── test_detector_profile.cpp             # C++ tests for ImageAnalyzer + DetectorProfile
```

## Testing

### C++ Tests (Google Test)

**test_algorithm** (36 tests):

| Suite | Tests | Description |
|-------|-------|-------------|
| `LineMergeTest` | 7 | Collinear merge, distant preserve, perpendicular, empty, single, AVG in both directions |
| `LineConnectTest` | 3 | Empty input, single segment, ValueManager |
| `AccuracyMeasureTest` | 7 | Perfect match, no detections, all FP, partial, both empty, reversed, sAP |
| `CoverageMeasureTest` | 5 | Pieces of a line, overlapping pieces, tolerances, slanted segment, empty sets |
| `GridSearchTest` | 5 | Single param, two params, empty space, int, bool |
| `RandomSearchTest` | 3 | Correct count, reproducible, within bounds |
| `ParamOptimizerTest` | 4 | Basic optimization, search by coverage, progress callback, cancellation |
| `GroundTruthTest` | 1 | make_entry |
| `SearchResultTest` | 1 | top_n |

**test_detector_profile** (33 tests):

| Suite | Tests | Description |
|-------|-------|-------------|
| `ImageAnalyzerTest` | 6 | Uniform, high contrast, noisy, empty throws, color, range validation |
| `ProfileHintsTest` | 5 | Suggest from uniform, a usual photo keeps the presets, thresholds follow the contrast, noise factors, clamp |
| `DetectorProfileTest` | 21 | Construction, from_hints, from_image, setters, name resolution, params for all 9 detectors, monotonicity (detail/gap/length/precision), adaptive factors, extreme values |
| `IntegrationTest` | 1 | Analyze → profile → params for all detectors |

**test_lsd_presets** (2 tests): the shipped presets of a detector name the same
parameters, and `DetectorProfile` with every slider at 50 gives the "balanced" one.

### Python Tests (pytest)

| Class | Tests | Description |
|-------|-------|-------------|
| `TestLineMerge` | 4 | Construction, collinear merge, distant preserve, empty |
| `TestLineConnect` | 2 | Construction, empty input |
| `TestAccuracyMeasure` | 4 | Perfect match, no detections, threshold property, sAP |
| `TestCoverageMeasure` | 2 | Pieces of a line, search by coverage |
| `TestGroundTruth` | 2 | make_entry, repr |
| `TestSearchStrategy` | 4 | Grid single param, grid bool, random count, reproducible |
| `TestParamOptimizer` | 2 | Construction, basic optimization |
| `TestEnums` | 3 | MergeType, OptimMetric, DetectorId |
| `TestImageAnalyzer` | 6 | Uniform, noisy, high contrast, repr, suggest_profile, hints clamp |
| `TestDetectorProfile` | 12 | Construction, from_hints, from_image, supported_detectors, to_params, all detectors, name conversion, setters, repr, detail affects thresholds |
