---
question: What does the direction layer add to a detection in the Line Analyzer, before and with the display path that skips the float direction?
answer: On 4 cores it adds 16 to 17 % to LsdEL and LsdEP at 2 megapixels, down from about 100 %, near the 12 to 15 % of the magnitude layer. On 1 core it adds about a third.
measured: 2026-12-29
machine: 4 cores of an Intel Xeon at 2.6 GHz, built with --config=release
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
| LsdEL | 4 | 75 | 150 (2.02) | 88 (1.16) | 106 (1.15) |
| LsdEP | 4 | 84 | 201 (1.96) | 98 (1.17) | 96 (1.12) |
| LsdHoughP | 4 | 740 | 848 (1.09) | 761 (1.03) | 778 (0.97) |
| LsdEL | 1 | 73 | 145 (1.99) | 97 (1.33) | 82 (1.14) |
| LsdEP | 1 | 80 | 153 (1.91) | 104 (1.30) | 90 (1.13) |
| LsdHoughP | 1 | 798 | 766 (1.10) | 799 (1.00) | 733 (1.04) |

The ratio in parentheses is to the bare detection of the same run. The runs of the
three columns follow one another, so their bare times differ a little, and "Bare"
states that of "now".

The layer alone:

| Step | 4 cores | 1 core |
| --- | --- | --- |
| Before: compute the float64 direction | 78 ms | 74 ms |
| Before: map it to 8 bit (`to_display`) | 23 ms | 23 ms |
| Now: `direction_to_display` of `gx` and `gy` | 8 ms | 32 ms |

## Reading

- With four cores the direction costs about what the magnitude costs. With one core it
  is a third of what it was and still over the target by about a tenth of a detection.
- The image is the same as before: a test compares every gradient pair a 3x3 Sobel of
  8 bit images can give, and every built-in detector's direction of a noise image.
- Only one image was measured. An image with more flat area asks `atan2` less often.

## How to reproduce

```bash
bazel run --config=release //python/lsfm_analyzer:benchmark
```

It prints the table `detector, layer dir`, with the "before" column measured with the
display path switched off, and the table `direction alone`.
`OPENCV_FOR_THREADS_NUM=1` limits it to one core.

The test of equal images is `bazel test //libs/imgproc:test_direction_display`.
