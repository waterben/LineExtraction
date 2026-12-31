---
question: How much does PrecisionOptimize gain on the lines a detector finds?
answer: On pictures with known edges and no noise it lowers the median distance of a detected line from its edge from 0.14 to 0.18 px to below 0.04 px, and below 0.02 px with bicubic in place of bilinear interpolation. With noise of 20 gray values it lowers it by a quarter to a third.
measured: 2026-12-29
machine: 4 cores of an Intel Xeon at 2.6 GHz, built with -c opt, one thread
data: 20 synthetic pictures of 500x500 px with 25 rectangles each, at four levels of noise
program: evaluation/python/tools/refinement_report.py
---
# Line Refinement Report

[`PrecisionOptimize`](../concepts/line-refinement.md) on the lines of `LsdCC`, `LsdCP`
and `LsdEL` with their "balanced" presets. Every pixel of a picture holds the share of it
that a rectangle covers, blurred with a Gaussian of 0.8 px, so the edges are known
exactly. The optimizer reads the Sobel magnitude of the picture and runs with its
defaults, but for the interpolation.

## Results

A detected segment counts if it lies within 2 px and 5° of an edge. Its error is the mean
distance of its end points from the edge's line. **Median** and **90th** are that
percentile of the errors in px, **Angle** the median difference of the directions.
**Before** is the segment as detected, **after** the refined one.

| Detector | Noise | Interpolation | Lines | Median before | Median after | 90th before | 90th after | Angle before | Angle after | µs per line |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| LsdCC | 0 | bilinear | 1997 | 0.179 | 0.038 | 0.358 | 0.108 | 0.214° | 0.080° | 82 |
| LsdCC | 0 | bicubic | 1997 | 0.179 | 0.017 | 0.358 | 0.042 | 0.214° | 0.036° | 70 |
| LsdCP | 0 | bilinear | 2002 | 0.138 | 0.034 | 0.328 | 0.103 | 0.179° | 0.071° | 82 |
| LsdCP | 0 | bicubic | 2002 | 0.138 | 0.014 | 0.328 | 0.034 | 0.179° | 0.033° | 70 |
| LsdEL | 0 | bilinear | 2010 | 0.182 | 0.036 | 0.380 | 0.105 | 0.230° | 0.074° | 83 |
| LsdEL | 0 | bicubic | 2010 | 0.182 | 0.017 | 0.380 | 0.041 | 0.230° | 0.034° | 69 |
| LsdCC | 5 | bilinear | 2000 | 0.160 | 0.052 | 0.364 | 0.135 | 0.256° | 0.112° | 82 |
| LsdCC | 5 | bicubic | 2000 | 0.160 | 0.038 | 0.364 | 0.092 | 0.256° | 0.082° | 70 |
| LsdCP | 5 | bilinear | 2014 | 0.138 | 0.049 | 0.322 | 0.122 | 0.223° | 0.109° | 82 |
| LsdCP | 5 | bicubic | 2014 | 0.138 | 0.037 | 0.322 | 0.084 | 0.223° | 0.079° | 68 |
| LsdEL | 5 | bilinear | 2013 | 0.166 | 0.050 | 0.374 | 0.136 | 0.256° | 0.108° | 84 |
| LsdEL | 5 | bicubic | 2013 | 0.166 | 0.037 | 0.374 | 0.091 | 0.256° | 0.077° | 71 |
| LsdCC | 10 | bilinear | 1987 | 0.164 | 0.081 | 0.385 | 0.204 | 0.309° | 0.167° | 86 |
| LsdCC | 10 | bicubic | 1987 | 0.164 | 0.072 | 0.385 | 0.174 | 0.309° | 0.151° | 72 |
| LsdCP | 10 | bilinear | 2049 | 0.146 | 0.079 | 0.315 | 0.192 | 0.270° | 0.174° | 84 |
| LsdCP | 10 | bicubic | 2049 | 0.146 | 0.070 | 0.315 | 0.162 | 0.270° | 0.152° | 69 |
| LsdEL | 10 | bilinear | 2027 | 0.166 | 0.079 | 0.375 | 0.200 | 0.305° | 0.169° | 85 |
| LsdEL | 10 | bicubic | 2027 | 0.166 | 0.072 | 0.375 | 0.169 | 0.305° | 0.147° | 70 |
| LsdCC | 20 | bilinear | 1765 | 0.235 | 0.161 | 0.654 | 0.429 | 0.567° | 0.386° | 82 |
| LsdCC | 20 | bicubic | 1765 | 0.235 | 0.155 | 0.654 | 0.415 | 0.567° | 0.381° | 69 |
| LsdCP | 20 | bilinear | 1933 | 0.213 | 0.159 | 0.502 | 0.372 | 0.572° | 0.407° | 78 |
| LsdCP | 20 | bicubic | 1933 | 0.213 | 0.155 | 0.502 | 0.362 | 0.572° | 0.406° | 66 |
| LsdEL | 20 | bilinear | 1822 | 0.221 | 0.150 | 0.600 | 0.386 | 0.502° | 0.350° | 84 |
| LsdEL | 20 | bicubic | 1822 | 0.221 | 0.146 | 0.600 | 0.367 | 0.502° | 0.340° | 70 |

## Reading

- Refinement pays most on clean images. Without noise the median error falls to a fifth
  to a quarter with bilinear interpolation and to about a tenth with bicubic.
- Bicubic is more accurate than the default at every level of noise and took less time.
  With noise the two come close.
- With 20 gray values of noise the median falls by 25 to 34 %, and the 90th percentile by
  26 to 39 %.
- The refinement starts from the detected line and moves it at most 1 px. It does not
  find lines the detector missed, and it keeps their lengths.

The pictures have straight step edges on flat ground. Texture, curved edges and lens
distortion were not measured.

## How to reproduce

```bash
bazel run -c opt //evaluation/python:refinement_report
```
