# le_algorithm — Python Bindings for Algorithm Library

Python bindings for the `libs/algorithm` C++ library using [pybind11](https://pybind11.readthedocs.io/).

## Overview

This module provides post-processing, accuracy evaluation, and automated
parameter optimization for line segment detection pipelines:

- **LineMerge** — merge collinear / near-collinear line segments
- **LineConnect** — connect nearby segments via gradient evidence
- **AccuracyMeasure** — precision, recall, F1, and structural AP (sAP)
- **CoverageMeasure** — precision, recall and F1 by the length that lines share
- **GroundTruthLoader** — load / save ground truth annotations (CSV)
- **ImageAnalyzer** — image property analysis (contrast, noise, edges, range)
- **DetectorProfile** — intuitive 4-slider parameter profiles for all 9 LSD detectors
- **ParamOptimizer** — automated hyperparameter search (grid + random)
- **AccuracyResult**, **CoverageResult**, **EvalResult**, **SearchResult** — result containers
- **ParamRange** — search space definition helpers
- **PrecisionOptimize** — headless line position optimizer (L-BFGS-B)
- **PresetStore** — load/query optimized detector parameter presets (JSON)
- **LineContinuityOptimizer** — unified geometry + gradient-assisted merge
- **line_nfa_contrast**, **line_nfa_orientation** — significance of each line (number of false alarms)
- **Enums**: `MergeType`, `OptimMetric`, `DetectorId`, `PrecisionSearchStrategy`, `PrecisionStopStrategy`, `InterpolationMode`, `ContinuityMergeType`

Images are passed as NumPy arrays and automatically converted to/from
`cv::Mat`.  Line segments use `le_geometry.LineSegment_f64` (double
precision) by default.

> **Dependency:** `le_algorithm` imports `le_geometry` at load time.
> Both modules must be available.

## Quick Start

```python
import numpy as np
import le_algorithm as alg
import le_geometry as geo

# Create some test segments
seg_a = geo.LineSegment_f64.from_endpoints(0, 0, 10, 0)
seg_b = geo.LineSegment_f64.from_endpoints(12, 0, 22, 0)

# Merge collinear segments
merger = alg.LineMerge(max_dist=20.0, angle_error=10.0)
merged = merger.merge_lines([seg_a, seg_b])
print(f"Merged {2} -> {len(merged)} segments")  # 2 -> 1
```

## LineMerge

Iteratively merges pairs of line segments that are near-collinear, based
on endpoint distance, angle difference, perpendicular distance, and
parallel gap thresholds.

### Construction

```python
# Default parameters
merger = alg.LineMerge()

# Custom parameters
merger = alg.LineMerge(
    max_dist=20.0,        # max endpoint distance (px)
    angle_error=5.0,      # max angle difference (degrees)
    distance_error=3.0,   # max perpendicular distance (px)
    parallel_error=10.0,  # max parallel gap (px)
    merge_type=alg.MergeType.STANDARD,  # or MergeType.AVG
)
```

### Usage

```python
segments = [
    geo.LineSegment_f64.from_endpoints(0, 0, 50, 0),
    geo.LineSegment_f64.from_endpoints(55, 0, 100, 0),
    geo.LineSegment_f64.from_endpoints(0, 50, 100, 50),
]

merged = merger.merge_lines(segments)
print(f"{len(segments)} -> {len(merged)} segments")
```

### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `max_dist` | float | 20.0 | Maximum endpoint distance for candidates |
| `angle_error` | float | 5.0 | Maximum angle difference (degrees) |
| `distance_error` | float | 3.0 | Maximum perpendicular distance |
| `parallel_error` | float | 10.0 | Maximum parallel gap |
| `merge_type` | `MergeType` | `STANDARD` | `STANDARD` (furthest endpoints) or `AVG` |

### MergeType Enum

| Value | Description |
|-------|-------------|
| `MergeType.STANDARD` | Keep the two furthest endpoints |
| `MergeType.AVG` | Average endpoint positions |

## LineConnect

Connects nearby segment endpoints when the gradient magnitude along the
connecting path is strong enough.  Evaluates all four endpoint pairings
and selects the one with the highest gradient response.

### Construction

```python
connector = alg.LineConnect()
connector = alg.LineConnect(
    max_radius=15.0,   # max endpoint distance to consider (px)
    accuracy=2.0,      # sampling step along path (px)
    threshold=10.0,    # min average gradient magnitude
)
```

### Usage

```python
import cv2

img = cv2.imread("image.png", cv2.IMREAD_GRAYSCALE)
magnitude = np.float32(img)  # or compute via Sobel

connected = connector.connect_lines(segments, magnitude)
```

### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `max_radius` | float | 15.0 | Maximum endpoint distance to consider |
| `accuracy` | float | 2.0 | Sampling step along connecting path |
| `threshold` | float | 10.0 | Minimum average gradient magnitude |

## AccuracyMeasure

Computes detection quality metrics by matching detected segments to ground
truth using endpoint distance.  A match requires the minimum of the two
endpoint distance averages (forward and reversed) to be below the
threshold.

### Construction

```python
measure = alg.AccuracyMeasure(threshold=5.0)
```

### Evaluate

```python
detected = [geo.LineSegment_f64.from_endpoints(0, 0, 10, 0)]
ground_truth = [geo.LineSegment_f64.from_endpoints(0, 0, 10, 0)]

result = measure.evaluate(detected, ground_truth)
print(f"P={result.precision:.3f}  R={result.recall:.3f}  F1={result.f1:.3f}")
print(f"TP={result.true_positives}  FP={result.false_positives}  FN={result.false_negatives}")
```

### Structural AP (sAP)

Averages F1 across multiple distance thresholds in one call:

```python
sap = measure.structural_ap(detected, ground_truth, thresholds=[5, 10, 15])
print(f"sAP = {sap:.3f}")
```

### Properties

| Property | Type | Description |
|----------|------|-------------|
| `threshold` | float | Matching threshold in pixels (read/write) |

### AccuracyResult

| Field | Type | Description |
|-------|------|-------------|
| `precision` | float | TP / (TP + FP) |
| `recall` | float | TP / (TP + FN) |
| `f1` | float | Harmonic mean of precision and recall |
| `true_positives` | int | Detected segments matching ground truth |
| `false_positives` | int | Detected segments without match |
| `false_negatives` | int | Ground truth segments without match |

### On NumPy Arrays

`AccuracyMeasure` (also named `AccuracyMeasure_f64`) measures arrays directly,
with no object per line. `lines` holds the analyzer's `(m, 6)` rows `x1, y1,
x2, y2, normal_x, normal_y`, `truth` holds `(n, 4)` rows `x1, y1, x2, y2`.

```python
result = measure.evaluate_rows(lines, truth)        # AccuracyResult
sap = measure.structural_ap_rows(lines, truth)      # thresholds 5, 10, 15
pairs = measure.match_rows(lines, truth)            # (k, 2) int32: line, truth
```

The array functions release Python's lock while they compare. Values that are
not finite, a ground truth line without length and a line row without a normal
raise `ValueError`.

## Matching with Ground Truth

Unlike `AccuracyMeasure`, every line that passes the set checks matches, as in
the Line Analyzer's GT Inspector
([values and checks](../README.md#matching-lines-with-ground-truth)).

```python
# None leaves a check out; the defaults are 1.5 px, 4 degrees and an error of 1.
pairs, values = alg.match_ground_truth(truth, lines, max_distance=1.5,
                                       max_angle=4.0, max_error=1.0,
                                       max_matches=None)
# pairs:  (k, 2) int32    truth and line indices
# values: (k, 5) float64  error, angle_diff, length_diff, dist_start, dist_end

one = alg.compare_to_truth(truth[0], lines[0])      # (5,), distances signed
```

The angle of a line is that of its normal. `error` is not a number if both ends
of a line project onto the point where it crosses the truth line. More than
`max_matches` matches raise `ValueError`.

## CoverageMeasure

Compares by length instead of by segment: precision is the share of the detected
length that lies on ground truth, recall the share of the ground truth length that is
detected. A line found in pieces counts for what the pieces cover. It needs ground
truth that marks every line.

```python
measure = alg.CoverageMeasure(max_distance=2.0, max_angle=10.0)  # pixels, degrees
result = measure.evaluate(detected, ground_truth)
print(f"P={result.precision:.3f}  R={result.recall:.3f}  F1={result.f1:.3f}")
print(f"{result.truth_covered:.0f} of {result.truth_length:.0f} px found")
```

A `ParamOptimizer` uses it after `optimizer.measure = alg.OptimMeasure.COVERAGE`.

### CoverageResult

| Field | Type | Description |
|-------|------|-------------|
| `precision` | float | `detected_covered / detected_length` |
| `recall` | float | `truth_covered / truth_length` |
| `f1` | float | Harmonic mean of precision and recall |
| `detected_length`, `detected_covered` | float | Length of the detected segments, and the part on ground truth, in pixels |
| `truth_length`, `truth_covered` | float | Length of the ground truth, and the detected part, in pixels |

## GroundTruthLoader

Load and save ground truth annotations in CSV format.

### CSV Format

```csv
image_name,x1,y1,x2,y2
img001.png,10,20,100,20
img001.png,50,10,50,90
img002.png,0,0,200,200
```

Segments are automatically grouped by image name.

### Text of Unknown Origin

`parse_ground_truth` reads a whole file from `bytes` or `str`, never from a path,
strictly and [within bounds](../README.md#text-of-unknown-origin). It returns a
dict of image name to an `(n, 4)` array, in the order of first appearance; a file
of `x1,y1,x2,y2` lines has the one name `""`.

```python
images = alg.parse_ground_truth(data)               # ValueError names the line
options = alg.NormalizedGroundTruth(image_width=16384, image_height=16384,
                                    reduced_scale=16, offset=0.5)
images = alg.parse_ground_truth(data, normalized=options, rows=image.shape[0])
```

### Usage

```python
# Load from file
entries = alg.GroundTruthLoader.load_csv("ground_truth.csv")
for entry in entries:
    print(f"{entry.image_name}: {len(entry.segments)} segments")

# Create programmatically
segments = [geo.LineSegment_f64.from_endpoints(10, 20, 100, 20)]
entry = alg.GroundTruthLoader.make_entry("test.png", segments)
print(entry)  # <GroundTruthEntry('test.png', 1 segments)>

# Save to file
alg.GroundTruthLoader.save_csv("output.csv", [entry])
```

### GroundTruthEntry

| Field | Type | Description |
|-------|------|-------------|
| `image_name` | str | Image file name |
| `segments` | list[LineSegment_f64] | Ground truth line segments |

## ImageAnalyzer

Static analyzer that extracts measurable image properties (contrast, noise
level, edge density, dynamic range). All properties are normalized to
[0, 1]. Works with both grayscale and color images (auto-converted internally).

### Usage

```python
import numpy as np
import le_algorithm as alg

# Analyze a grayscale image
img = np.random.randint(0, 255, (480, 640), dtype=np.uint8)
props = alg.ImageAnalyzer.analyze(img)

print(f"Contrast:      {props.contrast:.3f}")
print(f"Noise level:   {props.noise_level:.3f}")
print(f"Edge density:  {props.edge_density:.3f}")
print(f"Dynamic range: {props.dynamic_range:.3f}")

# Suggest profile sliders based on image properties
hints = props.suggest_profile()
print(f"Suggested detail:    {hints.detail:.0f}%")
print(f"Suggested gap_tol:   {hints.gap_tolerance:.0f}%")
print(f"Suggested min_len:   {hints.min_length:.0f}%")
print(f"Suggested precision: {hints.precision:.0f}%")
print(f"Contrast factor:     {hints.contrast_factor:.2f}")
print(f"Noise factor:        {hints.noise_factor:.2f}")
```

### ImageProperties

| Field | Type | Range | Description |
|-------|------|-------|-------------|
| `contrast` | float | 0–1 | Normalized intensity standard deviation |
| `noise_level` | float | 0–1 | Robust noise estimate (MAD of Laplacian) |
| `edge_density` | float | 0–1 | Fraction of strong-gradient pixels |
| `dynamic_range` | float | 0–1 | Percentile spread (5th–95th) |

### ProfileHints

Returned by `ImageProperties.suggest_profile()`. Contains suggested slider
values and adaptive scaling factors.

| Field | Type | Range | Description |
|-------|------|-------|-------------|
| `detail` | float | 0–100 | Suggested detail level |
| `gap_tolerance` | float | 0–100 | Suggested gap tolerance |
| `min_length` | float | 0–100 | Suggested minimum length |
| `precision` | float | 0–100 | Suggested precision level |
| `contrast_factor` | float | 0.1–2.0 | Adaptive contrast scaling (<1 for low-contrast images) |
| `noise_factor` | float | 0.5–2.0 | Adaptive noise scaling (>1 for noisy images) |

Methods:

| Method | Description |
|--------|-------------|
| `clamp()` | Clamp sliders to [0, 100], the contrast factor to [0.1, 2.0] and the noise factor to [0.5, 2.0] |

## DetectorProfile

Translates 4 intuitive percentage sliders (0–100%) into concrete detector
parameters for all 9 supported LSD detectors. Supports adaptive scaling
via `ImageAnalyzer`-produced hints.

### Construction

```python
# Manual slider values (defaults: all 50%)
profile = alg.DetectorProfile()
profile = alg.DetectorProfile(
    detail=70,           # 0=coarse, 100=fine
    gap_tolerance=30,    # 0=strict, 100=tolerant
    min_length=50,       # 0=keep all, 100=long only
    precision=80,        # 0=rough/fast, 100=sub-pixel
)

# From ProfileHints (includes adaptive factors)
hints = alg.ProfileHints()
hints.detail = 70
hints.contrast_factor = 1.3
profile = alg.DetectorProfile(hints)
# or: profile = alg.DetectorProfile.from_hints(hints)

# Image-adaptive (analyze + suggest + translate)
profile = alg.DetectorProfile.from_image(img)
```

### Generating Parameters

```python
# By DetectorId enum
params = profile.to_params(alg.DetectorId.LSD_FGIOI)

# By name string (case-insensitive)
params = profile.to_params_by_name("LsdFGioi")

# Inspect generated parameters
for p in params:
    print(f"  {p['name']} = {p['value']}")
```

### Properties

| Property | Type | Range | Description |
|----------|------|-------|-------------|
| `detail` | float | 0–100 | Detail level (read/write) |
| `gap_tolerance` | float | 0–100 | Gap tolerance (read/write) |
| `min_length` | float | 0–100 | Minimum length (read/write) |
| `precision` | float | 0–100 | Precision level (read/write) |
| `contrast_factor` | float | 0.1–2.0 | Adaptive contrast factor (read/write) |
| `noise_factor` | float | 0.5–2.0 | Adaptive noise factor (read/write) |

### Static Methods

| Method | Description |
|--------|-------------|
| `from_image(img)` | Analyze image and create adapted profile |
| `from_hints(hints)` | Create profile from ProfileHints |
| `supported_detectors()` | List all supported detector name strings |

### DetectorId Enum

| Value | Description |
|-------|-------------|
| `DetectorId.LSD_CC` | Connected Components |
| `DetectorId.LSD_CP` | Connected Components with Patterns |
| `DetectorId.LSD_BURNS` | Burns |
| `DetectorId.LSD_FBW` | Fast Burns-Wassermann |
| `DetectorId.LSD_FGIOI` | Grompone von Gioi |
| `DetectorId.LSD_EDLZ` | EDLines |
| `DetectorId.LSD_EL` | Edge Linking |
| `DetectorId.LSD_EP` | Edge Patterns |
| `DetectorId.LSD_HOUGHP` | Probabilistic Hough |

### Utility Functions

```python
# Convert between enum and string
name = alg.detector_id_to_name(alg.DetectorId.LSD_FGIOI)  # "LsdFGioi"
did  = alg.detector_name_to_id("LsdFGioi")                 # DetectorId.LSD_FGIOI
```

### End-to-End Example

```python
import numpy as np
import le_algorithm as alg

# 1. Create or load an image
img = np.random.randint(0, 255, (480, 640), dtype=np.uint8)

# 2. Analyze image properties
props = alg.ImageAnalyzer.analyze(img)
print(f"Image: contrast={props.contrast:.2f}, noise={props.noise_level:.2f}")

# 3. Get adaptive hints
hints = props.suggest_profile()
print(f"Suggested: detail={hints.detail:.0f}%, precision={hints.precision:.0f}%")

# 4. Create profile (optionally override sliders)
profile = alg.DetectorProfile.from_hints(hints)
profile.detail = 80  # bump detail

# 5. Generate parameters for desired detectors
for name in alg.DetectorProfile.supported_detectors():
    params = profile.to_params_by_name(name)
    print(f"\n{name}:")
    for p in params:
        print(f"  {p['name']} = {p['value']}")
```

## Search Strategies

Search strategies generate parameter configurations for `ParamOptimizer`.

### ParamRange

Defines a single parameter's search bounds:

```python
# Floating-point range
r = alg.ParamRange("alpha", min_val=0.1, max_val=2.0, step=0.1)

# Integer range
r = alg.ParamRange.make_int("kernel_size", min_val=3, max_val=15, step=2)

# Boolean (true/false)
r = alg.ParamRange.make_bool("refine")

# Inspect
print(r)  # ParamRange('alpha', 0.1, 2.0, step=0.1)
print(r.name, r.min_val, r.max_val, r.step)
```

### GridSearchStrategy

Exhaustive Cartesian product of all parameter values:

```python
strategy = alg.GridSearchStrategy()
space = [
    alg.ParamRange("a", 0.0, 1.0, 0.5),
    alg.ParamRange.make_bool("flag"),
]

configs = strategy.generate(space)
# configs is a list of lists of dicts:
# [[{"name": "a", "value": 0.0}, {"name": "flag", "value": False}],
#  [{"name": "a", "value": 0.0}, {"name": "flag", "value": True}],
#  [{"name": "a", "value": 0.5}, {"name": "flag", "value": False}],
#  ...]
print(f"{len(configs)} configurations")  # 3 * 2 = 6
```

### RandomSearchStrategy

Uniform random sampling with optional seed for reproducibility:

```python
strategy = alg.RandomSearchStrategy(num_samples=200, seed=42)
configs = strategy.generate(space)
print(f"{len(configs)} configurations")  # 200

# Reproducible: same seed => same configs
s1 = alg.RandomSearchStrategy(50, seed=42)
s2 = alg.RandomSearchStrategy(50, seed=42)
assert s1.generate(space) == s2.generate(space)  # True
```

## ParamOptimizer

Orchestrates automated hyperparameter search:

1. Generates candidate configurations via a `SearchStrategy`.
2. Runs a user-supplied detection function with each configuration.
3. Evaluates output against ground truth using `AccuracyMeasure`.
4. Tracks the best result and optionally reports progress.

### Construction

```python
optimizer = alg.ParamOptimizer(
    metric=alg.OptimMetric.F1,      # F1, PRECISION, or RECALL
    match_threshold=5.0,             # endpoint matching threshold (px)
    verbose=False,                   # print progress to stdout
)
```

### Detection Function

The detection callback receives:

- `src` — the source image as a NumPy array
- `params` — a **list of dicts**, each with `"name"` and `"value"` keys

It must return a **list of `LineSegment_f64`**.

```python
def detect_fn(src: np.ndarray, params: list[dict]) -> list[geo.LineSegment_f64]:
    """Run detection with the given parameters."""
    # Extract parameter values
    param_dict = {p["name"]: p["value"] for p in params}

    alpha = float(param_dict["alpha"])
    refine = bool(param_dict.get("refine", False))

    # ... run your detector ...
    return detected_segments
```

### Full Optimization Example

```python
import numpy as np
import le_algorithm as alg
import le_geometry as geo

# 1. Prepare ground truth
gt_segments = [
    geo.LineSegment_f64.from_endpoints(10, 10, 90, 10),
    geo.LineSegment_f64.from_endpoints(10, 50, 90, 50),
]
ground_truth = [alg.GroundTruthLoader.make_entry("test.png", gt_segments)]

# 2. Prepare images
test_img = np.zeros((100, 100), dtype=np.uint8)
images = [("test.png", test_img)]

# 3. Define search space
space = [
    alg.ParamRange("sensitivity", 0.0, 1.0, 0.1),
    alg.ParamRange.make_bool("refine"),
]

# 4. Define detection function
def detect_fn(src, params):
    param_dict = {p["name"]: p["value"] for p in params}
    sensitivity = float(param_dict["sensitivity"])
    if sensitivity >= 0.3:
        return gt_segments  # simplified — return perfect detections
    return []

# 5. Run optimization
optimizer = alg.ParamOptimizer(metric=alg.OptimMetric.F1, match_threshold=5.0)
strategy = alg.GridSearchStrategy()

result = optimizer.optimize(
    strategy, space, images, ground_truth, detect_fn,
    progress=lambda step, total, score: (
        print(f"[{step}/{total}] best={score:.3f}") or True
    ),
)

# 6. Inspect results
print(f"Best F1: {result.best_score:.3f}")
print(f"Best params: {result.best_params}")
print(f"Total configs evaluated: {result.total_configs}")

# Top 3 results
for r in result.top_n(3):
    print(f"  score={r.score:.3f}  params={r.params}")
```

### Progress Callback

An optional callback called after each configuration is evaluated.
Return `False` to cancel the search early:

```python
def progress(step: int, total: int, best_score: float) -> bool:
    print(f"[{step}/{total}] best={best_score:.3f}")
    if best_score >= 0.99:
        return False  # stop early — good enough
    return True

result = optimizer.optimize(strategy, space, images, gt, detect_fn,
                            progress=progress)
```

### OptimMetric Enum

| Value | Description |
|-------|-------------|
| `OptimMetric.F1` | F1 score (harmonic mean of precision/recall) |
| `OptimMetric.PRECISION` | Optimize for precision only |
| `OptimMetric.RECALL` | Optimize for recall only |

### SearchResult

| Field / Property | Type | Description |
|------------------|------|-------------|
| `best_params` | list[dict] | Best parameter configuration (read-only) |
| `best_score` | float | Best metric score achieved |
| `total_configs` | int | Total configurations evaluated |
| `all_results` | list[EvalResult] | All evaluation results |
| `top_n(n)` | list[EvalResult] | Top N results sorted by score |

### EvalResult

| Field / Property | Type | Description |
|------------------|------|-------------|
| `params` | list[dict] | Parameter configuration (read-only) |
| `accuracy` | AccuracyResult | Mean precision, recall and F1 of the chosen `measure` |
| `mean_detections` | float | Mean number of detected segments per image |
| `score` | float | Optimized metric value |

## Parameter Dict Convention

In Python, parameter configurations are represented as **lists of dicts**
(not C++ `NameValuePair` objects).  Each dict has two keys:

```python
{"name": "quant_error", "value": 2.5}
```

Values are native Python types (`float`, `int`, `bool`) depending on the
parameter type defined in `ParamRange`.

This convention applies to:

- `params` argument in `detect_fn` (called by `ParamOptimizer.optimize`)
- `SearchResult.best_params`
- `EvalResult.params`
- Return values of `GridSearchStrategy.generate()` / `RandomSearchStrategy.generate()`

## PrecisionOptimize

Headless line segment position optimizer.  Refines line segments by
maximizing gradient response along the segment within a box of shift and
rotation: L-BFGS-B by default, or BFGS, L-BFGS-B or CG when
`line_optimizer_has_cppoptlib` is true.
All parameters are exposed via a dict-based interface.

### Construction

```python
# Default parameters
opt = alg.PrecisionOptimize()

# From parameter dict
opt = alg.PrecisionOptimize({
    "search_range_d": 2.0,
    "search_range_r": 1.5,
    "interpolation": 2,       # 0=nearest, 1=nearest_round, 2=bilinear, 3=bicubic
    "search_strategy": 0,     # 0=BFGS, 1=L-BFGS-B, 2=CG (BFGS and CG need cppoptlib)
    "stop_strategy": 0,       # 0=delta, 1=gradient_norm
})
```

### Usage

```python
# Optimize single segment
# mean_magnitude: the maximized mean gradient magnitude along it, higher is better
mean_magnitude, optimized = opt.optimize_line(magnitude, segment)

# Optimize batch
mean_magnitudes, optimized_list = opt.optimize_all(magnitude, segments)

# Parameter inspection
params = opt.get_params()         # dict of current values
descs = opt.param_descriptions()  # dict of descriptions
opt.set_params({"search_range_d": 3.0})  # ValueError for an unknown name
```

### Quality Surface

The mean magnitude the optimizer maximizes, on a grid around a line:

```python
opt = alg.PrecisionOptimize({"search_range_d": 2.0, "search_range_r": 3.0})
values, value, shift, rotation, best = opt.surface(magnitude, segment, 41, 21)
```

`values` is a `float64` array of shape `(rotation_samples, shift_samples)`: the
columns run over the shifts from `-search_range_d` to `search_range_d`, the rows
over the rotations from `-search_range_r` to `search_range_r` (degrees), both
ends included, and a cell of a line without a sample in the image is 0. `value`
is the mean at the line, the middle of the grid for odd numbers of samples.
`shift` (pixels), `rotation` (degrees) and `best` are what the optimizer finds
from the line within the same ranges. Fewer than 2 samples, or a magnitude that
is not `float32` or `int32`, raise a `ValueError`.

`surface`, `optimize_line` and `optimize_all` release the Python interpreter
lock while they work, so other threads keep running. Do not change the
optimizer's parameters or the magnitude array from another thread meanwhile.

### Related Enums

| Enum | Values | Description |
|------|--------|-------------|
| `PrecisionSearchStrategy` | `BFGS`, `LBFGS`, `CG` | Search method; BFGS and CG need the cppoptlib build (`line_optimizer_has_cppoptlib`), otherwise every value runs L-BFGS-B |
| `PrecisionStopStrategy` | `DELTA`, `GRAD_NORM` | Convergence criterion |
| `InterpolationMode` | `NEAREST`, `NEAREST_ROUND`, `BILINEAR`, `BICUBIC` | Gradient sampling |

## PresetStore

Load and query optimized detector parameter presets from JSON files
generated by `optimize_presets.py`.

```python
# Load from file
store = alg.PresetStore("lsd_presets.json")

# Or from JSON string
store = alg.PresetStore.from_string(json_content)

# Query by DetectorId enum
params = store.get(alg.DetectorId.LSD_CC, "balanced")

# Query by name string
params = store.get_by_name("LsdCC", "balanced")

# Inspect
print(store.preset_names())    # ["fast", "balanced", "accurate"]
print(store.detector_names())  # ["LsdCC", "LsdBurns", ...]
print(store.has(alg.DetectorId.LSD_CC, "fast"))  # True
score = store.score(alg.DetectorId.LSD_CC, "balanced")

# Carry parameters over to a variant with another edge source: every number both
# "balanced" presets name is multiplied by the ratio of the two
params = alg.DetectorProfile(80, 50, 50, 50).to_params(alg.DetectorId.LSD_EL)
params = store.carry_over(params, "LsdEL", "LsdEL SQ Odd")

# Preset name constants
alg.PresetStore.FAST       # "fast"
alg.PresetStore.BALANCED   # "balanced"
alg.PresetStore.ACCURATE   # "accurate"
```

## LineContinuityOptimizer

Unified line segment continuity optimizer with two modes:

1. **Geometry-only merge**: Merges collinear segments by angle, distance,
   perpendicular distance, and parallel gap constraints.
2. **Gradient-assisted merge**: Same geometric checks plus gradient evidence
   along connecting paths.

### Construction

```python
# Default parameters
lco = alg.LineContinuityOptimizer()

# Custom geometry-only parameters
lco = alg.LineContinuityOptimizer(
    max_dist=20.0,
    angle_error=5.0,
    distance_error=3.0,
    parallel_error=10.0,
    merge_type=alg.ContinuityMergeType.STANDARD,
)

# Full parameters (geometry + gradient)
lco = alg.LineContinuityOptimizer(
    max_dist=20.0, angle_error=5.0, distance_error=3.0,
    parallel_error=10.0, merge_type=alg.ContinuityMergeType.STANDARD,
    accuracy=2.0, threshold=10.0,
)

# From parameter dict
lco = alg.LineContinuityOptimizer({"max_dist": 15.0, "angle_error": 3.0})
```

### Usage

```python
# Mode 1: geometry-only merge
merged = lco.optimize(segments)

# Mode 2: gradient-assisted merge
merged = lco.optimize(segments, magnitude)

# Mode 3: auto-compute magnitude from image
merged, magnitude = lco.optimize_with_image(segments, grayscale_img)

# Parameter access
params = lco.get_params()
lco.set_params({"max_dist": 25.0})
descs = lco.param_descriptions()
```

### ContinuityMergeType Enum

| Value | Description |
|-------|-------------|
| `ContinuityMergeType.STANDARD` | Keep the two furthest endpoints |
| `ContinuityMergeType.AVG` | Average endpoint positions |

## Line Significance

Two functions give every line the value -log10(NFA): higher is more significant,
and 0 means that one false alarm is expected. A line of fewer than two pixels
gets -1.

```python
# Contrast: by the smallest gradient magnitude along the line
values = alg.line_nfa_contrast(lines, magnitude)

# Orientation: by how many gradients agree with the line's normal
values = alg.line_nfa_orientation(lines, gx, gy, tau=22.5, p=0.125)

kept = [line for line, value in zip(lines, values) if value >= 0]
```

`lines` are `LineSegment_f64`. The images have one channel of `uint8`, `int16`,
`int32`, `float32` or `float64` values; an unusable image, parameter or line
raises `ValueError`. A contrast value depends on all the lines given. See
[Line significance](../README.md#line-significance-nfa) for the definitions.

## Type Suffixes

Templated classes are available in double (default) and float variants:

| Python Class | C++ Type | Precision |
|-------------|----------|----------|
| `LineMerge` | `LineMerge<double>` | f64 |
| `LineMerge_f32` | `LineMerge<float>` | f32 |
| `LineConnect` | `LineConnect<double>` | f64 |
| `LineConnect_f32` | `LineConnect<float>` | f32 |
| `AccuracyMeasure` | `AccuracyMeasure<double>` | f64 |
| `AccuracyMeasure_f32` | `AccuracyMeasure<float>` | f32 |
| `CoverageMeasure` | `CoverageMeasure<double>` | f64 |
| `CoverageMeasure_f32` | `CoverageMeasure<float>` | f32 |
| `LineContinuityOptimizer` | `LineContinuityOptimizer<double>` | f64 |
| `LineContinuityOptimizer_f32` | `LineContinuityOptimizer<float>` | f32 |

Non-templated classes (`GroundTruthLoader`, `ParamOptimizer`, `PrecisionOptimize`,
`PresetStore`, search strategies, enums) have no suffix.

## Build & Test

```bash
# Build the Python extension module
bazel build //libs/algorithm/python:le_algorithm

# Run Python tests
bazel test //libs/algorithm/python:test_le_algorithm

# Run with verbose output
bazel test //libs/algorithm/python:test_le_algorithm --test_output=all
```
