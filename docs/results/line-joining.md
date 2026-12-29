---
question: Does joining detected lines, or filtering them by their NFA, improve them on photos?
answer: With its defaults, LineContinuityOptimizer gives 16 to 31 % fewer lines on York Urban and lowers the F1 by 0.02 to 0.03. The contrast NFA filter raises the F1 of the "accurate" preset by 0.02 to 0.04 with about half the lines.
measured: 2026-12-29
machine: 4 cores of an Intel Xeon at 2.6 GHz, built with -c opt
data: York Urban with every line marked (51 test photos)
program: evaluation/python/tools/line_joining_report.py
---
# Line Joining and NFA Filter Report

The lines of LsdCC, LsdCP and LsdEL on photos, as detected, after each way to
[join them](../concepts/line-joining.md) and after each filter by their number of false
alarms (NFA).

## Results

- **P**, **R** and **F1** compare lengths (`CoverageMeasure`, 2 px and 10°): the share of
  the detected length on marked lines, the share of the marked length found, and their
  harmonic mean.
- **Whole lines F1** pairs one line with one marked line whose end points are at most
  5 px away on average (`AccuracyMeasure`).
- **Lines** and **Length** are means per photo and per line.
- **Time** is the median time per photo of the step alone, without the detection.

### Joining, preset "balanced"

The classes run with their defaults. "with distance_error 1" is
`LineContinuityOptimizer` with a perpendicular distance of 1 px instead of 3 px.
"LineConnect, max_angle 5" joins only lines whose directions differ by at most 5°.

| Detector | Joining | P | R | F1 | Whole lines F1 | Lines | Length (px) | Time (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| LsdCC | as detected | 0.799 | 0.618 | 0.690 | 0.264 | 375 | 50.5 | 0.0 |
| LsdCC | LineMerge | 0.784 | 0.579 | 0.659 | 0.222 | 265 | 60.9 | 6.7 |
| LsdCC | LineContinuityOptimizer | 0.784 | 0.579 | 0.659 | 0.222 | 265 | 60.9 | 1.8 |
| LsdCC | with distance_error 1 | 0.795 | 0.619 | 0.689 | 0.244 | 339 | 56.2 | 1.8 |
| LsdCC | with the gradient, threshold 10 | 0.775 | 0.579 | 0.656 | 0.200 | 249 | 65.7 | 1.7 |
| LsdCC | with the gradient, threshold 50 | 0.776 | 0.579 | 0.656 | 0.202 | 251 | 65.0 | 1.8 |
| LsdCC | LineConnect | 0.247 | 0.076 | 0.115 | 0.016 | 88 | 75.2 | 1.2 |
| LsdCC | LineConnect, max_angle 5 | 0.580 | 0.235 | 0.332 | 0.090 | 200 | 44.3 | 7.0 |
| LsdCP | as detected | 0.849 | 0.568 | 0.673 | 0.291 | 366 | 43.3 | 0.0 |
| LsdCP | LineMerge | 0.834 | 0.538 | 0.647 | 0.249 | 253 | 55.3 | 5.9 |
| LsdCP | LineContinuityOptimizer | 0.834 | 0.538 | 0.647 | 0.249 | 253 | 55.3 | 1.8 |
| LsdCP | with distance_error 1 | 0.844 | 0.570 | 0.673 | 0.271 | 320 | 49.9 | 1.8 |
| LsdCP | with the gradient, threshold 10 | 0.822 | 0.540 | 0.645 | 0.222 | 235 | 60.8 | 1.7 |
| LsdCP | with the gradient, threshold 50 | 0.823 | 0.540 | 0.645 | 0.223 | 236 | 60.5 | 1.6 |
| LsdCP | LineConnect | 0.268 | 0.076 | 0.117 | 0.023 | 84 | 72.7 | 1.3 |
| LsdCP | LineConnect, max_angle 5 | 0.625 | 0.233 | 0.336 | 0.102 | 191 | 42.6 | 7.5 |
| LsdEL | as detected | 0.777 | 0.492 | 0.596 | 0.281 | 389 | 37.0 | 0.0 |
| LsdEL | LineMerge | 0.760 | 0.474 | 0.577 | 0.243 | 328 | 40.4 | 9.8 |
| LsdEL | LineContinuityOptimizer | 0.760 | 0.474 | 0.577 | 0.243 | 328 | 40.4 | 2.3 |
| LsdEL | with distance_error 1 | 0.773 | 0.493 | 0.595 | 0.262 | 367 | 39.5 | 2.1 |
| LsdEL | with the gradient, threshold 10 | 0.753 | 0.475 | 0.576 | 0.227 | 316 | 42.6 | 2.2 |
| LsdEL | with the gradient, threshold 50 | 0.754 | 0.476 | 0.577 | 0.228 | 317 | 42.4 | 2.3 |
| LsdEL | LineConnect | 0.227 | 0.051 | 0.083 | 0.011 | 58 | 84.6 | 1.2 |
| LsdEL | LineConnect, max_angle 5 | 0.576 | 0.230 | 0.325 | 0.139 | 259 | 33.1 | 17.2 |

### Filtering by NFA, preset "balanced"

"NFA below 1" keeps the lines that noise would give less than once. The last three rows
keep the same number of lines per photo, chosen by three different rankings.

| Detector | Filter | P | R | F1 | Whole lines F1 | Lines | Length (px) | Time (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| LsdCC | as detected | 0.799 | 0.618 | 0.690 | 0.264 | 375 | 50.5 | 0.0 |
| LsdCC | contrast NFA below 1 | 0.828 | 0.561 | 0.660 | 0.261 | 304 | 52.4 | 16.2 |
| LsdCC | orientation NFA below 1 | 0.829 | 0.603 | 0.690 | 0.263 | 328 | 54.2 | 6.8 |
| LsdCC | 100 longest | 0.874 | 0.385 | 0.525 | 0.111 | 100 | 100.4 | 1.7 |
| LsdCC | 100 best by contrast NFA | 0.918 | 0.339 | 0.483 | 0.153 | 100 | 79.2 | 16.1 |
| LsdCC | 100 best by orientation NFA | 0.890 | 0.385 | 0.527 | 0.122 | 100 | 98.5 | 6.9 |
| LsdCP | as detected | 0.849 | 0.568 | 0.673 | 0.291 | 366 | 43.3 | 0.0 |
| LsdCP | contrast NFA below 1 | 0.870 | 0.538 | 0.657 | 0.288 | 325 | 44.2 | 15.9 |
| LsdCP | orientation NFA below 1 | 0.867 | 0.557 | 0.671 | 0.287 | 334 | 45.4 | 10.0 |
| LsdCP | 100 longest | 0.902 | 0.358 | 0.503 | 0.123 | 100 | 86.4 | 2.8 |
| LsdCP | 100 best by contrast NFA | 0.937 | 0.318 | 0.463 | 0.153 | 100 | 72.3 | 21.7 |
| LsdCP | 100 best by orientation NFA | 0.913 | 0.357 | 0.503 | 0.129 | 100 | 85.3 | 10.1 |
| LsdEL | as detected | 0.777 | 0.492 | 0.596 | 0.281 | 389 | 37.0 | 0.0 |
| LsdEL | contrast NFA below 1 | 0.836 | 0.442 | 0.569 | 0.271 | 269 | 43.7 | 20.7 |
| LsdEL | orientation NFA below 1 | 0.868 | 0.455 | 0.587 | 0.216 | 191 | 62.0 | 10.4 |
| LsdEL | 100 longest | 0.871 | 0.369 | 0.507 | 0.119 | 100 | 92.3 | 3.1 |
| LsdEL | 100 best by contrast NFA | 0.914 | 0.315 | 0.457 | 0.156 | 100 | 73.3 | 16.6 |
| LsdEL | 100 best by orientation NFA | 0.891 | 0.369 | 0.511 | 0.130 | 100 | 90.3 | 6.5 |

### Filtering by NFA, preset "accurate"

| Detector | Filter | P | R | F1 | Whole lines F1 | Lines | Length (px) | Time (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| LsdCC | as detected | 0.622 | 0.819 | 0.700 | 0.313 | 1968 | 17.9 | 0.0 |
| LsdCC | contrast NFA below 1 | 0.746 | 0.739 | 0.737 | 0.392 | 979 | 25.1 | 16.5 |
| LsdCC | orientation NFA below 1 | 0.799 | 0.683 | 0.730 | 0.326 | 568 | 37.8 | 11.9 |
| LsdCC | 100 longest | 0.892 | 0.370 | 0.513 | 0.108 | 100 | 95.0 | 8.8 |
| LsdCC | 100 best by contrast NFA | 0.932 | 0.336 | 0.481 | 0.149 | 100 | 77.6 | 17.3 |
| LsdCC | 100 best by orientation NFA | 0.897 | 0.370 | 0.513 | 0.115 | 100 | 94.1 | 11.9 |
| LsdCP | as detected | 0.662 | 0.782 | 0.711 | 0.325 | 1743 | 17.5 | 0.0 |
| LsdCP | contrast NFA below 1 | 0.779 | 0.707 | 0.736 | 0.393 | 936 | 23.5 | 15.8 |
| LsdCP | orientation NFA below 1 | 0.814 | 0.651 | 0.716 | 0.325 | 545 | 35.7 | 10.5 |
| LsdCP | 100 longest | 0.877 | 0.356 | 0.495 | 0.111 | 100 | 89.1 | 7.6 |
| LsdCP | 100 best by contrast NFA | 0.939 | 0.319 | 0.463 | 0.151 | 100 | 72.3 | 16.3 |
| LsdCP | 100 best by orientation NFA | 0.902 | 0.355 | 0.499 | 0.117 | 100 | 86.5 | 10.6 |
| LsdEL | as detected | 0.594 | 0.745 | 0.655 | 0.309 | 1518 | 20.8 | 0.0 |
| LsdEL | contrast NFA below 1 | 0.750 | 0.645 | 0.686 | 0.369 | 675 | 30.0 | 15.6 |
| LsdEL | orientation NFA below 1 | 0.788 | 0.636 | 0.696 | 0.292 | 454 | 43.1 | 10.6 |
| LsdEL | 100 longest | 0.857 | 0.371 | 0.507 | 0.106 | 100 | 95.8 | 6.5 |
| LsdEL | 100 best by contrast NFA | 0.919 | 0.320 | 0.462 | 0.151 | 100 | 74.3 | 16.1 |
| LsdEL | 100 best by orientation NFA | 0.876 | 0.369 | 0.508 | 0.115 | 100 | 93.5 | 10.7 |

## Reading

- On these photos, joining with the default settings makes the lines fewer and longer,
  and not better. `distance_error` 3 px is wider than the 2 px in which a line counts, so
  a joined line can leave both of the lines it came from. With 1 px the F1 is within
  0.001 of the lines as detected, with 6 to 13 % fewer lines. The score of whole lines is
  lower after every way of joining.
- `LineMerge` and `LineContinuityOptimizer` give the same lines without the gradient. The
  second is 3 to 5 times as fast.
- The gradient lets `LineContinuityOptimizer` bridge more gaps. It joins a few lines more
  and lowers the precision by about 0.01.
- `LineConnect` should not be used on a detector's output as it is. It joins any two
  lines whose ends are close and have some gradient between them, at a corner too, and
  replaces both by the straight line between their far ends.
- The NFA filter helps where a detector gives many short lines, as with the "accurate"
  preset: the F1 rises and about half of the lines or more are gone. With "balanced",
  whose settings were already chosen for the best F1, it trades recall for precision.
- To keep only a given number of lines, the contrast NFA picks more precise ones than the
  length does (0.91 to 0.94 against 0.86 to 0.90), and the orientation NFA picks ones only
  a little more precise than the length does.

The photos are of buildings and rooms in daylight. Images with more noise or with lines
broken by occlusion were not measured, and joining may do more there.

## How to reproduce

```bash
./tools/scripts/setup_york_urban_lines.sh
bazel run -c opt //evaluation/python:line_joining_report -- \
    --image-dir $PWD/resources/datasets/YorkUrban/images \
    --truth $PWD/resources/datasets/ground_truth/york_urban_lines_test_gt.csv
```
