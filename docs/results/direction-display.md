---
question: What does the direction layer add to a detection in the Line Analyzer, before and with the display path that skips the float direction?
answer: It adds 10 to 14 % to LsdEL and LsdEP at 2 megapixels, on 4 cores and on 1, down from about 100 %. That is within the target of a fifth.
measured: 2026-12-29
machine: 4 cores of an Intel Xeon at 2.8 GHz with AVX2, built with --config=release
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

A `detect` request with the layer against `detect` of the `le_lsd` detector alone, in
milliseconds. Each value is the mean of two runs, each the median of 21.

| Detector | Cores | Bare | With `dir`, before | With `dir`, now | With `mag` |
| --- | --- | --- | --- | --- | --- |
| LsdEL | 4 | 82 | 186 (2.06) | 89 (1.10) | 93 (1.16) |
| LsdEP | 4 | 85 | 172 (1.89) | 93 (1.10) | 96 (1.12) |
| LsdHoughP | 4 | 789 | 841 (1.08) | 832 (1.06) | 797 (0.98) |
| LsdEL | 1 | 84 | 166 (2.06) | 96 (1.14) | 106 (1.17) |
| LsdEP | 1 | 90 | 176 (1.92) | 101 (1.12) | 105 (1.12) |
| LsdHoughP | 1 | 771 | 832 (1.10) | 780 (1.01) | 804 (1.04) |

The ratio in parentheses is to the bare detection of the same run. The runs of the
three columns follow one another, so their bare times differ a little, and "Bare"
states that of "now".

The layer alone:

| Step | 4 cores | 1 core |
| --- | --- | --- |
| Before: compute the float64 direction | 58 ms | 60 ms |
| Before: map it to 8 bit (`to_display`) | 20 ms | 21 ms |
| Now: `direction_to_display` of `gx` and `gy` | 3 ms | 9 ms |
| Now, on a processor without AVX2 | 5 ms | 15 ms |

## Reading

- The direction costs no more than the magnitude, with four cores and with one.
- On one core, the AVX2 path (eight pixels at a time) is what brings the layer within
  the target with room to spare.
- The image is the same as before: a test compares every gradient pair a 3x3 Sobel of
  8 bit images can give, and every built-in detector's direction of a noise image.
- Only one image was measured. An image with more flat area asks `atan2` less often.
  The times of this shared machine vary by about a fifth from run to run, so compare
  values within a row.

## How to reproduce

```bash
bazel run --config=release //python/lsfm_analyzer:benchmark
```

It prints the table `detector, layer dir`, with the "before" column measured with the
display path switched off, and the table `direction alone`.
`OPENCV_FOR_THREADS_NUM=1` limits it to one core, and `OPENCV_CPU_DISABLE=AVX2`
switches the AVX2 path off.

The test of equal images is `bazel test //libs/imgproc:test_direction_display`.
