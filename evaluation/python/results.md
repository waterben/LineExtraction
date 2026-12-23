# Parameter Optimization — Detection Statistics

Evaluation of all 9 LSD detectors on the **York Urban** dataset (102 images,
12 122 ground-truth line segments) using three parameter strategies:

| Strategy     | Description |
|:-------------|:------------|
| **default**  | Detector's built-in defaults (no `DetectorProfile`). |
| **profile**  | `DetectorProfile(50, 50, 50, 50)` — neutral sliders, no adaptive factors. |
| **adaptive** | `DetectorProfile.from_image(img)` — image-adaptive profile. |

Matching threshold: 5 px (endpoint distance), the default of
`detector_statistics.py`.

The annotations are in the detectors' pixel coordinates, with the center of the
first pixel at 0: `tools/scripts/convert_ground_truth.py` subtracts 1 px on York
Urban and 0.5 px on Wireframe.

Both sections come from one optimized build (`-c opt`) and one machine (4 cores
of an Intel Xeon at 2.1 GHz, December 2026), one detector at a time:

```bash
bazel run -c opt //evaluation/python:detector_statistics -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_gt.csv \
    --image-dir $PWD/resources/datasets/YorkUrban/images
bazel run -c opt //evaluation/python:detector_statistics -- \
    --ground-truth $PWD/resources/datasets/ground_truth/wireframe_gt.csv \
    --image-dir $PWD/resources/datasets/Wireframe/images --max-images 50
```

A second run gives the same scores and detection counts. The times moved by up to
about 40% between the two runs, so a smaller difference between two detectors
means nothing.

---

## Presets

The three presets of each detector in `resources/presets/lsd_presets.json`, on
all images of both sets. `optimize_presets.py` chose them on **York Urban** (102
images, 500 random parameter sets per detector and 501 near the best of them).
**Wireframe** (462 images) took no part in the search.

- **balanced** is the set with the best F1.
- **accurate** is the set with the best recall. Its precision is very low.
- **fast** is the set with the best precision among those that reach at least half
  of the recall of "balanced".

| Detector   | Preset   | York P | York R | York F1 | York det/img | Wireframe P | Wireframe R | Wireframe F1 | Wireframe det/img |
|:-----------|:---------|-------:|-------:|--------:|-------------:|------------:|------------:|-------------:|------------------:|
| LsdCC      | fast     | 0.229 | 0.143 | 0.157 |    50 | 0.321 | 0.126 | 0.170 |    29 |
| LsdCC      | balanced | 0.171 | 0.283 | 0.190 |   169 | 0.219 | 0.264 | 0.229 |    95 |
| LsdCC      | accurate | 0.026 | 0.507 | 0.048 |  2921 | 0.028 | 0.525 | 0.053 |  1752 |
| LsdCP      | fast     | 0.237 | 0.129 | 0.147 |    44 | 0.313 | 0.106 | 0.149 |    25 |
| LsdCP      | balanced | 0.173 | 0.254 | 0.184 |   138 | 0.234 | 0.217 | 0.216 |    71 |
| LsdCP      | accurate | 0.012 | 0.471 | 0.023 |  5718 | 0.012 | 0.482 | 0.022 |  3812 |
| LsdBurns   | fast     | 0.269 | 0.154 | 0.171 |    49 | 0.334 | 0.145 | 0.191 |    32 |
| LsdBurns   | balanced | 0.196 | 0.302 | 0.212 |   150 | 0.249 | 0.274 | 0.250 |    84 |
| LsdBurns   | accurate | 0.012 | 0.508 | 0.023 |  6651 | 0.012 | 0.540 | 0.024 |  4357 |
| LsdFBW     | fast     | 0.275 | 0.166 | 0.182 |    50 | 0.341 | 0.139 | 0.186 |    30 |
| LsdFBW     | balanced | 0.194 | 0.327 | 0.217 |   174 | 0.241 | 0.300 | 0.257 |    97 |
| LsdFBW     | accurate | 0.015 | 0.520 | 0.028 |  5307 | 0.016 | 0.545 | 0.031 |  3313 |
| LsdFGioi   | fast     | 0.284 | 0.151 | 0.172 |    42 | 0.374 | 0.133 | 0.182 |    27 |
| LsdFGioi   | balanced | 0.208 | 0.300 | 0.217 |   135 | 0.267 | 0.269 | 0.255 |    77 |
| LsdFGioi   | accurate | 0.082 | 0.496 | 0.133 |   731 | 0.096 | 0.490 | 0.157 |   406 |
| LsdEDLZ    | fast     | 0.223 | 0.138 | 0.149 |    51 | 0.304 | 0.117 | 0.161 |    28 |
| LsdEDLZ    | balanced | 0.159 | 0.275 | 0.180 |   181 | 0.206 | 0.238 | 0.212 |    91 |
| LsdEDLZ    | accurate | 0.033 | 0.412 | 0.059 |  1825 | 0.037 | 0.405 | 0.066 |  1030 |
| LsdEL      | fast     | 0.178 | 0.130 | 0.131 |    68 | 0.266 | 0.134 | 0.169 |    37 |
| LsdEL      | balanced | 0.142 | 0.254 | 0.165 |   188 | 0.211 | 0.243 | 0.217 |    89 |
| LsdEL      | accurate | 0.029 | 0.476 | 0.052 |  2423 | 0.030 | 0.479 | 0.056 |  1440 |
| LsdEP      | fast     | 0.162 | 0.138 | 0.129 |    81 | 0.241 | 0.145 | 0.171 |    46 |
| LsdEP      | balanced | 0.128 | 0.268 | 0.157 |   228 | 0.192 | 0.256 | 0.211 |   105 |
| LsdEP      | accurate | 0.019 | 0.473 | 0.036 |  3651 | 0.019 | 0.484 | 0.037 |  2367 |
| LsdHoughP  | fast     | 0.087 | 0.069 | 0.065 |   102 | 0.135 | 0.061 | 0.073 |    52 |
| LsdHoughP  | balanced | 0.068 | 0.119 | 0.077 |   224 | 0.098 | 0.130 | 0.100 |   143 |
| LsdHoughP  | accurate | 0.024 | 0.191 | 0.040 |  1176 | 0.035 | 0.204 | 0.057 |   654 |

Reproduce the search with:

```bash
bazel run -c opt //evaluation/python:optimize_presets -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_gt.csv \
    --image-dir $PWD/resources/datasets/YorkUrban/images \
    --samples 500 --jobs 4 --output $PWD/resources/presets/lsd_presets.json
```

---

## Image Property Analysis (102 images)

| Property      |  Mean  |  Std   |  Min   |  Max   | Median |
|:--------------|-------:|-------:|-------:|-------:|-------:|
| contrast      | 0.4752 | 0.0811 | 0.2251 | 0.7356 | 0.4742 |
| noise_level   | 0.3396 | 0.1447 | 0.1483 | 0.8401 | 0.2965 |
| edge_density  | 0.3817 | 0.0653 | 0.2005 | 0.5390 | 0.3794 |
| dynamic_range | 0.7668 | 0.1095 | 0.3843 | 0.9765 | 0.7843 |

---

## Aggregate Results

All numbers are computed over 102 images per (detector, strategy) pair.

| Detector   | Strategy | mP    | mR    | mF1   | σF1   | mdF1  | μP    | μR    | μF1   | det/img | ms/img |
|:-----------|:---------|------:|------:|------:|------:|------:|------:|------:|------:|--------:|-------:|
| **LsdCP**  | adaptive | 0.125 | 0.344 | **0.163** | 0.089 | 0.152 | 0.126 | 0.288 | 0.175 |  272.9 |   8.9 |
| **LsdCC**  | adaptive | 0.123 | 0.355 | **0.163** | 0.088 | 0.146 | 0.123 | 0.299 | 0.175 |  288.0 |   8.5 |
| LsdCP      | profile  | 0.116 | 0.352 | 0.158 | 0.086 | 0.145 | 0.118 | 0.303 | 0.170 |  304.9 |   9.1 |
| LsdCC      | profile  | 0.113 | 0.364 | 0.156 | 0.084 | 0.141 | 0.115 | 0.315 | 0.169 |  324.4 |   8.1 |
| LsdEDLZ    | adaptive | 0.126 | 0.258 | 0.148 | 0.086 | 0.134 | 0.126 | 0.208 | 0.157 |  196.2 |  13.5 |
| LsdEDLZ    | profile  | 0.117 | 0.261 | 0.145 | 0.085 | 0.127 | 0.118 | 0.218 | 0.153 |  218.7 |  12.3 |
| LsdFGioi   | profile  | 0.078 | 0.401 | 0.121 | 0.096 | 0.083 | 0.080 | 0.433 | 0.135 |  643.8 |  60.1 |
| LsdEL      | adaptive | 0.070 | 0.457 | 0.112 | 0.093 | 0.071 | 0.070 | 0.478 | 0.123 |  805.8 |   8.8 |
| LsdEL      | profile  | 0.063 | 0.470 | 0.103 | 0.087 | 0.068 | 0.064 | 0.500 | 0.113 |  934.7 |   8.4 |
| LsdEDLZ    | default  | 0.060 | 0.350 | 0.096 | 0.077 | 0.067 | 0.064 | 0.371 | 0.109 |  689.4 |  16.6 |
| LsdFGioi   | default  | 0.060 | 0.338 | 0.095 | 0.084 | 0.058 | 0.062 | 0.385 | 0.106 |  740.0 |  70.7 |
| LsdEP      | adaptive | 0.052 | 0.461 | 0.088 | 0.079 | 0.052 | 0.051 | 0.493 | 0.092 | 1148.4 |  10.2 |
| LsdEP      | profile  | 0.050 | 0.469 | 0.086 | 0.077 | 0.057 | 0.049 | 0.506 | 0.089 | 1225.4 |   8.3 |
| LsdFGioi   | adaptive | 0.051 | 0.260 | 0.079 | 0.073 | 0.054 | 0.050 | 0.273 | 0.084 |  656.1 |  89.5 |
| LsdFBW     | adaptive | 0.045 | 0.479 | 0.079 | 0.076 | 0.044 | 0.046 | 0.551 | 0.085 | 1426.4 |  24.4 |
| LsdBurns   | adaptive | 0.041 | 0.328 | 0.069 | 0.067 | 0.040 | 0.042 | 0.373 | 0.075 | 1058.4 |  20.9 |
| LsdFBW     | profile  | 0.038 | 0.479 | 0.067 | 0.066 | 0.041 | 0.039 | 0.556 | 0.072 | 1707.5 |  28.1 |
| LsdFBW     | default  | 0.037 | 0.501 | 0.066 | 0.066 | 0.039 | 0.039 | 0.573 | 0.073 | 1751.6 |  41.8 |
| LsdBurns   | profile  | 0.036 | 0.350 | 0.063 | 0.060 | 0.036 | 0.038 | 0.404 | 0.070 | 1251.5 |  17.5 |
| LsdCP      | default  | 0.035 | 0.457 | 0.061 | 0.062 | 0.034 | 0.036 | 0.518 | 0.068 | 1687.5 |  13.1 |
| LsdCC      | default  | 0.034 | 0.459 | 0.060 | 0.061 | 0.032 | 0.036 | 0.523 | 0.067 | 1747.5 |  10.5 |
| LsdEP      | default  | 0.015 | 0.456 | 0.027 | 0.035 | 0.013 | 0.014 | 0.540 | 0.028 | 4516.5 |  13.5 |
| LsdEL      | default  | 0.014 | 0.464 | 0.026 | 0.035 | 0.013 | 0.014 | 0.550 | 0.027 | 4739.8 |  11.3 |
| LsdHoughP  | adaptive | 0.015 | 0.039 | 0.018 | 0.022 | 0.013 | 0.010 | 0.032 | 0.015 |  375.2 |  46.5 |
| LsdBurns   | default  | 0.007 | 0.466 | 0.013 | 0.016 | 0.007 | 0.007 | 0.555 | 0.014 | 9481.1 |  33.7 |
| LsdHoughP  | profile  | 0.009 | 0.038 | 0.013 | 0.016 | 0.008 | 0.006 | 0.032 | 0.011 |  609.3 |  50.5 |
| LsdHoughP  | default  | 0.003 | 0.062 | 0.006 | 0.008 | 0.002 | 0.003 | 0.086 | 0.006 | 3285.8 |  99.9 |

**Legend:**
mP = mean precision, mR = mean recall, mF1 = mean F1 (macro-averaged over images),
σF1 = std-dev of F1, mdF1 = median F1,
μP / μR / μF1 = micro-averaged precision / recall / F1 (pooled TP/FP/FN),
det/img = mean detections per image, ms/img = mean detection time per image.

---

## Best Strategy per Detector

| Detector   | Best Strategy | mF1   | Improvement over default |
|:-----------|:--------------|------:|:-------------------------|
| LsdCP      | adaptive      | 0.163 | +166% (0.061 → 0.163)    |
| LsdCC      | adaptive      | 0.163 | +172% (0.060 → 0.163)    |
| LsdEDLZ    | adaptive      | 0.148 | +55% (0.096 → 0.148)     |
| LsdFGioi   | profile       | 0.121 | +28% (0.095 → 0.121)     |
| LsdEL      | adaptive      | 0.112 | +323% (0.026 → 0.112)    |
| LsdEP      | adaptive      | 0.088 | +221% (0.027 → 0.088)    |
| LsdFBW     | adaptive      | 0.079 | +20% (0.066 → 0.079)     |
| LsdBurns   | adaptive      | 0.069 | +427% (0.013 → 0.069)    |
| LsdHoughP  | adaptive      | 0.018 | +219% (0.006 → 0.018)    |

---

## Key Findings

1. **The "balanced" preset beats every strategy of the tables below.** Its F1 on
   York Urban lies between 0.18 and 0.22 for all detectors but `LsdEL` (0.17),
   `LsdEP` (0.16) and `LsdHoughP` (0.08), and between 0.21 and 0.26 on Wireframe
   for all but `LsdHoughP` (0.10).

2. **The presets need much higher edge thresholds and longer edges than the
   defaults and `DetectorProfile` use**, so that they report a fraction of the
   segments. The annotations hold the main lines of a scene, not every edge.

3. **Adaptive parameters improve every detector but LsdFGioi.**
   8 of 9 detectors achieve their best F1 with the adaptive strategy
   (`DetectorProfile.from_image`). Only LsdFGioi prefers the neutral
   profile (50/50/50/50).

4. **Against the defaults, the profiles gain by reducing over-detection.**
   Default parameters produce far too many segments (e.g. LsdBurns:
   9 481/img, adaptive 1 058/img).

5. **LsdCP and LsdCC are the strongest detectors without a preset**, with F1 =
   0.163 on York Urban when adapted to the image.

6. **LsdHoughP performs poorly across all strategies.** Its "balanced" preset
   reaches an F1 of 0.08 on York Urban.

---

## Bug Fix: LsdCP Segfault (Heap-Buffer-Overflow)

### Symptoms

Prior to the fix, LsdCP crashed with SIGSEGV (signal 11) when using
non-default parameters (profile or adaptive strategy) on certain images.
The crash was non-deterministic and appeared only when processing
multiple images sequentially.

### Root Cause

**Heap-buffer-overflow** in `LsdCP::computePatterns()` at
`libs/lsd/include/lsd/lsd_cp.hpp`, line 790.

The `move_idx` lambda inside `find_gap()` advances an index into the
edge map (`emap_`) without checking array bounds:

```cpp
// BEFORE (buggy)
auto move_idx = [&pemap, &pdmap](int& idx, char ndir) {
    idx += pdmap[static_cast<int>(ndir)][0];
    return pemap[idx];       // ← out-of-bounds read when idx escapes image
};
```

During gap detection, `find_gap()` calls `move_idx` repeatedly in a
loop (up to `max_gap_` iterations), then branches left (`edir - 2`) and
right (`edir + 2`). When the search reaches the image border (where
`emap_[idx] == -1`), subsequent calls continue stepping outward — past
the allocated `emap_` buffer — causing a heap-buffer-overflow.

With default parameters (`max_gap_ = 0`), the gap search loop never
executes, masking the bug. Profile/adaptive parameters set `max_gap_`
to 2–3, activating the code path.

### Fix

Added a bounds check in `move_idx` to return `-2` (used-pixel sentinel,
which stops the search) when the index leaves the valid range:

```cpp
// AFTER (fixed)
auto move_idx = [&pemap, &pdmap, this](int& idx, char ndir) -> char {
    idx += pdmap[static_cast<int>(ndir)][0];
    if (idx < 0 || idx >= this->size_) {
        return -2;
    }
    return pemap[idx];
};
```

Additionally, the `tolerance()` setter was hardened to prevent
`pat_tol_` from being set to zero (protecting a separate `size / pat_tol_`
division in `computePatterns()`):

```cpp
void tolerance(int pt) { pat_tol_ = std::max(1, pt); }
```

### Verification

- **AddressSanitizer**: 8 new crash-regression tests pass under ASAN
  (`bazel test --config=asan //libs/lsd:test_lsd_cp_crash`).
- **Full test suite**: All 75 library tests pass
  (`bazel test //libs/...`).
- **Full statistics run**: LsdCP now completes all 27 strategy
  combinations on 102 York Urban images without any crashes.

### Affected Files

| File | Change |
|:-----|:-------|
| `libs/lsd/include/lsd/lsd_cp.hpp` | Bounds check in `move_idx`; clamp in `tolerance()` setter |
| `libs/lsd/tests/test_lsd_cp_crash.cpp` | New ASAN regression test (8 test cases) |
| `evaluation/python/tools/detector_statistics.py` | `set_double` → `set_float` (matching Python binding API) |
| `evaluation/python/tools/optimize_presets.py` | Same `set_double` → `set_float` fix |

---

## Wireframe Dataset Evaluation

Evaluation of all 9 LSD detectors on the **Wireframe** dataset (50 images,
ground-truth line segments) using the same three parameter strategies.
Matching threshold: 5 px (endpoint distance).

### Aggregate Results (Wireframe)

| Detector   | Strategy | mP    | mR    | mF1   | σF1   | mdF1  | μP    | μR    | μF1   | det/img | ms/img |
|:-----------|:---------|------:|------:|------:|------:|------:|------:|------:|------:|--------:|-------:|
| **LsdCC**  | adaptive | 0.157 | 0.316 | **0.201** | 0.058 | 0.216 | 0.152 | 0.299 | 0.201 |  164.8 |   4.1 |
| **LsdCP**  | adaptive | 0.159 | 0.302 | **0.198** | 0.055 | 0.205 | 0.152 | 0.285 | 0.198 |  155.9 |   4.5 |
| LsdCC      | profile  | 0.144 | 0.318 | 0.192 | 0.059 | 0.191 | 0.139 | 0.302 | 0.191 |  181.4 |   5.7 |
| LsdCP      | profile  | 0.146 | 0.303 | 0.191 | 0.055 | 0.195 | 0.141 | 0.287 | 0.189 |  170.0 |   6.3 |
| LsdEDLZ    | adaptive | 0.172 | 0.235 | 0.189 | 0.057 | 0.191 | 0.166 | 0.219 | 0.189 |  109.9 |   8.5 |
| LsdEDLZ    | profile  | 0.160 | 0.229 | 0.180 | 0.060 | 0.181 | 0.152 | 0.215 | 0.178 |  117.6 |   9.3 |
| LsdEL      | adaptive | 0.080 | 0.431 | 0.132 | 0.047 | 0.135 | 0.077 | 0.426 | 0.130 |  464.0 |   5.4 |
| LsdEL      | profile  | 0.074 | 0.438 | 0.125 | 0.048 | 0.123 | 0.071 | 0.432 | 0.121 |  509.3 |   5.9 |
| LsdFGioi   | profile  | 0.078 | 0.340 | 0.125 | 0.049 | 0.123 | 0.074 | 0.339 | 0.122 |  378.8 |  33.0 |
| LsdEDLZ    | default  | 0.074 | 0.323 | 0.117 | 0.045 | 0.105 | 0.071 | 0.316 | 0.116 |  372.8 |   9.2 |
| LsdEP      | adaptive | 0.061 | 0.438 | 0.105 | 0.042 | 0.104 | 0.057 | 0.434 | 0.101 |  631.3 |   5.0 |
| LsdFBW     | adaptive | 0.059 | 0.489 | 0.104 | 0.043 | 0.101 | 0.054 | 0.488 | 0.098 |  750.9 |  14.8 |
| LsdEP      | profile  | 0.059 | 0.443 | 0.102 | 0.043 | 0.099 | 0.055 | 0.437 | 0.098 |  661.4 |   6.5 |
| LsdFGioi   | default  | 0.062 | 0.306 | 0.102 | 0.043 | 0.096 | 0.060 | 0.306 | 0.100 |  426.3 |  39.5 |
| LsdFGioi   | adaptive | 0.061 | 0.251 | 0.097 | 0.051 | 0.098 | 0.057 | 0.248 | 0.093 |  363.1 |  50.2 |
| LsdFBW     | profile  | 0.051 | 0.497 | 0.092 | 0.040 | 0.089 | 0.048 | 0.499 | 0.087 |  869.0 |  15.3 |
| LsdBurns   | adaptive | 0.046 | 0.307 | 0.079 | 0.034 | 0.075 | 0.044 | 0.306 | 0.077 |  581.7 |   9.8 |
| LsdFBW     | default  | 0.043 | 0.502 | 0.078 | 0.033 | 0.072 | 0.042 | 0.503 | 0.077 | 1011.9 |  22.7 |
| LsdBurns   | profile  | 0.043 | 0.331 | 0.075 | 0.033 | 0.070 | 0.041 | 0.332 | 0.073 |  674.6 |  11.3 |
| LsdCP      | default  | 0.041 | 0.427 | 0.073 | 0.030 | 0.068 | 0.040 | 0.426 | 0.072 |  899.7 |   6.2 |
| LsdCC      | default  | 0.040 | 0.436 | 0.073 | 0.031 | 0.065 | 0.039 | 0.436 | 0.072 |  930.4 |   5.7 |
| LsdEP      | default  | 0.018 | 0.458 | 0.035 | 0.017 | 0.033 | 0.017 | 0.462 | 0.033 | 2254.3 |   7.5 |
| LsdEL      | default  | 0.018 | 0.475 | 0.034 | 0.016 | 0.033 | 0.017 | 0.477 | 0.033 | 2367.9 |   6.2 |
| LsdHoughP  | profile  | 0.017 | 0.038 | 0.021 | 0.017 | 0.015 | 0.011 | 0.037 | 0.017 |  281.3 |  25.5 |
| LsdHoughP  | adaptive | 0.024 | 0.021 | 0.019 | 0.025 | 0.013 | 0.016 | 0.020 | 0.018 |  102.3 |  23.7 |
| LsdBurns   | default  | 0.010 | 0.497 | 0.019 | 0.010 | 0.018 | 0.009 | 0.504 | 0.018 | 4715.2 |  15.7 |
| LsdHoughP  | default  | 0.006 | 0.082 | 0.011 | 0.008 | 0.009 | 0.005 | 0.084 | 0.010 | 1355.0 |  50.7 |

### Best Strategy per Detector (Wireframe)

| Detector   | Best Strategy | mF1   | Improvement over default |
|:-----------|:--------------|------:|:-------------------------|
| LsdCC      | adaptive      | 0.201 | +176% (0.073 → 0.201)    |
| LsdCP      | adaptive      | 0.198 | +171% (0.073 → 0.198)    |
| LsdEDLZ    | adaptive      | 0.189 | +61% (0.117 → 0.189)     |
| LsdEL      | adaptive      | 0.132 | +287% (0.034 → 0.132)    |
| LsdFGioi   | profile       | 0.125 | +22% (0.102 → 0.125)     |
| LsdEP      | adaptive      | 0.105 | +204% (0.035 → 0.105)    |
| LsdFBW     | adaptive      | 0.104 | +32% (0.078 → 0.104)     |
| LsdBurns   | adaptive      | 0.079 | +322% (0.019 → 0.079)    |
| LsdHoughP  | profile       | 0.021 | +90% (0.011 → 0.021)     |

### Cross-Dataset Comparison

| Detector   | Best (York Urban) | Best (Wireframe) | Δ mF1  |
|:-----------|:------------------|:-----------------|-------:|
| LsdCC      | 0.163 (adaptive) | 0.201 (adaptive) | +0.038 |
| LsdCP      | 0.163 (adaptive) | 0.198 (adaptive) | +0.035 |
| LsdEDLZ    | 0.148 (adaptive) | 0.189 (adaptive) | +0.040 |
| LsdEL      | 0.112 (adaptive) | 0.132 (adaptive) | +0.020 |
| LsdFGioi   | 0.121 (profile) | 0.125 (profile) | +0.003 |
| LsdEP      | 0.088 (adaptive) | 0.105 (adaptive) | +0.018 |
| LsdFBW     | 0.079 (adaptive) | 0.104 (adaptive) | +0.025 |
| LsdBurns   | 0.069 (adaptive) | 0.079 (adaptive) | +0.010 |
| LsdHoughP  | 0.018 (adaptive) | 0.021 (profile) | +0.002 |

**Key observations:**

- All detectors score **higher on Wireframe** than on York Urban,
  suggesting Wireframe's ground truth aligns better with the line
  segment extraction approach.
- **LsdCC** and **LsdCP** lead on both datasets among the strategies above
  (0.201 and 0.198 on Wireframe).
- `LsdEDLZ` comes next with F1 = 0.189.
- The **adaptive strategy wins for 7 of 9** detectors on Wireframe
  (vs 8 of 9 on York Urban). LsdFGioi and LsdHoughP prefer the neutral profile.
