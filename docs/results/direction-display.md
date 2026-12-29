---
question: What does the direction layer add to a detection in the Line Analyzer, before and with the display path that skips the float direction?
answer: On 4 cores it adds 11 to 12 % to LsdEL and LsdEP at 2 megapixels, down from about 100 %, the same as the magnitude layer. On 1 core it adds about a third.
measured: 2026-12-28
machine: 4 cores of an Intel Xeon at 2.3 GHz, built with --config=release
data: One drawn image of 1632 x 1224 px (300 quadrilaterals and noise, as `lsfm_analyzer.benchmark` draws it)
program: python/lsfm_analyzer/benchmark.py
---
# Direction Display Report

The [Line Analyzer](../../python/lsfm_analyzer/README.md) shows a layer of a detection
as an 8 bit image. For `dir` it used to compute the float64 direction and map it; now it
makes the image from the gradients
([how](../concepts/direction-display.md)). The target is that the lines and one layer add
at most a fifth to the bare detection.

## Results

A `detect` request with the layer against `detect` of the `le_lsd` detector alone, median
of 21 runs, in milliseconds.

| Detector | Cores | Bare | With `dir`, before | With `dir`, now | With `mag` |
| --- | --- | --- | --- | --- | --- |
| LsdEL | 4 | 52 | 112 (2.13) | 58 (1.12) | 60 (1.14) |
| LsdEP | 4 | 57 | 114 (2.01) | 68 (1.11) | 67 (1.12) |
| LsdHoughP | 4 | 448 | 508 (1.13) | 474 (1.01) | 464 (1.02) |
| LsdEL | 1 | 54 | 111 (2.06) | 70 (1.33) | 60 (1.13) |
| LsdEP | 1 | 61 | 119 (1.97) | 78 (1.29) | 68 (1.13) |
| LsdHoughP | 1 | 450 | 508 (1.13) | 457 (1.04) | 457 (1.01) |

The ratio to the bare detection of the same run is in parentheses.

The layer alone:

| Step | 4 cores | 1 core |
| --- | --- | --- |
| Before: compute the float64 direction | 40 ms | 40 ms |
| Before: map it to 8 bit (`to_display`) | 15 to 20 ms | 14 to 19 ms |
| Now: `direction_to_display` of `gx` and `gy` | 4 ms | 14 to 16 ms |

## Reading

- With four cores the direction costs what the magnitude costs. With one core it is half
  of what it was and still over the target by about a tenth of a detection.
- The image is the same as before: a test compares every gradient pair a 3x3 Sobel of
  8 bit images can give, and every built-in detector's direction of a noise image.
- Only one image was measured. An image with more flat area asks `atan2` less often.

## How to reproduce

```bash
bazel run --config=release //python/lsfm_analyzer:benchmark
```

It prints the `dir` rows under `detector, layer dir`. `OPENCV_FOR_THREADS_NUM=1` limits
it to one core. The "before" column is the same request with the fast path switched off
(`lsfm_analyzer.session._GRADIENT_DIRECTION = frozenset()`).

The test of equal images is `bazel test //libs/imgproc:test_direction_display`.
