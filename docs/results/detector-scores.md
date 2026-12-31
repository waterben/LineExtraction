---
question: How well does each line detector find the lines of photos, with its defaults and with the shipped presets?
answer: With the "balanced" preset LsdFGioi, LsdCC and LsdFBW lead with an F1 of 0.68 to 0.70 at about 370 lines per photo. Every detector gains over its defaults.
measured: 2026-12-28
machine: 4 cores of an Intel Xeon at 2.1 GHz, built with -c opt
data: York Urban with every line marked (51 test photos), Wireframe (50 and 462 photos)
program: evaluation/python/tools/detector_statistics.py
---
# Detector Scores

Evaluation of all 9 LSD detectors on 51 photos of the **York Urban** dataset in which
**every line is marked** (36,472 lines), using three parameter strategies:

| Strategy     | Description |
|:-------------|:------------|
| **default**  | Detector's built-in defaults (no `DetectorProfile`). |
| **profile**  | `DetectorProfile(50, 50, 50, 50)` — neutral sliders, no adaptive factors: the "balanced" preset. |
| **adaptive** | `DetectorProfile.from_image(img)` — image-adaptive profile. |

The 51 photos are the test half of the dataset's own split. The presets were chosen
on the other half, so no photo here took part in the search.

## What the scores count

York Urban's own annotation marks 12,122 lines on its 102 photos, only those that
follow the three main directions of the scene. The authors of Linelet marked 69,021
lines on the same photos (`york_urban_lines` in
[resources/README.md](../../resources/README.md#every-line-of-york-urban)). With the first annotation about
five of six real lines count as wrong detections, so the scores here use the second.

The scores compare lengths (`CoverageMeasure`): a detected and a marked line share
the part in which they lie within 2 px of each other and differ by at most 10° in
direction.

- **Precision (P)** is the share of the detected length that lies on marked lines.
- **Recall (R)** is the share of the marked length that is detected.
- A line that a detector breaks into pieces still counts as found. The number of
  lines per image tells how much it breaks them.

The annotations are in the detectors' pixel coordinates, with the center of the
first pixel at 0: `tools/scripts/convert_ground_truth.py` subtracts 0.7 px for this
annotation and 0.5 px on Wireframe.

All numbers come from optimized builds (`-c opt`) on one kind of machine (4 cores of an
Intel Xeon at 2.1 GHz): the tables of the present presets on 2026-12-26, the former
presets on 2026-12-28. The times were taken with one detector at a
time.

A second run gives the same scores and detection counts. The times move by up to
about 40% between two runs, so a smaller difference between two detectors means
nothing.

## Results

### Presets

The three presets of each detector in `resources/presets/lsd_presets.json`.
`optimize_presets.py` chose them on the 51 York Urban photos of the training half
(32,549 lines), among 500 random parameter sets per detector and 501 near the best
of them:

- **balanced** is the set with the best F1 among those that give at most 400 lines per
  image. The F1 of "accurate" shows that more lines can score still higher, but they
  slow down whatever uses them, and most of them are short.
- **fast** is the set with the best precision among those with at most 400 lines and
  at least half of the recall of "balanced".
- **accurate** is the set with the best recall among those with at least three
  quarters of the precision of "balanced", with any number of lines.

**Wireframe** (462 images) is a second test. Its annotation leaves out many lines, so a
precision would say little there: the table gives the share of the marked length
that is found, and the number of lines.

| Detector   | Preset   | York P | York R | York F1 | York det/img | Wireframe R | Wireframe det/img |
|:-----------|:---------|-------:|-------:|--------:|-------------:|------------:|------------------:|
| LsdCC      | fast     | 0.943 | 0.296 | 0.438 |    97 | 0.410 |    55 |
| LsdCC      | balanced | 0.799 | 0.618 | 0.690 |   375 | 0.683 |   204 |
| LsdCC      | accurate | 0.622 | 0.819 | 0.700 |  1968 | 0.801 |  1130 |
| LsdCP      | fast     | 0.947 | 0.276 | 0.415 |    99 | 0.382 |    54 |
| LsdCP      | balanced | 0.849 | 0.568 | 0.673 |   366 | 0.628 |   188 |
| LsdCP      | accurate | 0.662 | 0.782 | 0.711 |  1743 | 0.766 |   962 |
| LsdBurns   | fast     | 0.946 | 0.288 | 0.430 |   192 | 0.414 |   113 |
| LsdBurns   | balanced | 0.787 | 0.602 | 0.675 |   361 | 0.675 |   207 |
| LsdBurns   | accurate | 0.629 | 0.778 | 0.688 |  2231 | 0.780 |  1283 |
| LsdFBW     | fast     | 0.942 | 0.311 | 0.453 |   125 | 0.436 |    73 |
| LsdFBW     | balanced | 0.815 | 0.601 | 0.684 |   365 | 0.677 |   208 |
| LsdFBW     | accurate | 0.648 | 0.768 | 0.696 |  1639 | 0.772 |   945 |
| LsdFGioi   | fast     | 0.951 | 0.283 | 0.423 |   133 | 0.431 |    92 |
| LsdFGioi   | balanced | 0.856 | 0.605 | 0.701 |   356 | 0.680 |   212 |
| LsdFGioi   | accurate | 0.658 | 0.769 | 0.705 |   913 | 0.784 |   505 |
| LsdEDLZ    | fast     | 0.941 | 0.272 | 0.409 |    98 | 0.394 |    58 |
| LsdEDLZ    | balanced | 0.832 | 0.567 | 0.667 |   364 | 0.632 |   196 |
| LsdEDLZ    | accurate | 0.674 | 0.698 | 0.679 |  1142 | 0.715 |   659 |
| LsdEL      | fast     | 0.868 | 0.224 | 0.345 |   167 | 0.331 |   109 |
| LsdEL      | balanced | 0.777 | 0.492 | 0.596 |   389 | 0.565 |   190 |
| LsdEL      | accurate | 0.594 | 0.745 | 0.655 |  1518 | 0.752 |   853 |
| LsdEP      | fast     | 0.889 | 0.241 | 0.369 |   242 | 0.319 |   122 |
| LsdEP      | balanced | 0.780 | 0.508 | 0.608 |   388 | 0.584 |   188 |
| LsdEP      | accurate | 0.614 | 0.748 | 0.668 |  1522 | 0.749 |   853 |
| LsdHoughP  | fast     | 0.864 | 0.179 | 0.290 |   112 | 0.274 |    64 |
| LsdHoughP  | balanced | 0.584 | 0.350 | 0.414 |   339 | 0.431 |   158 |
| LsdHoughP  | accurate | 0.432 | 0.502 | 0.442 |  1044 | 0.600 |   594 |

#### Variants of LsdEL

The Line Analyzer's 15 variants of `LsdEL` differ in what finds the edges: another
gradient, a quadrature filter or phase congruency. Each has presets of its own, from
the same search as above.

| Detector         | Preset   | York P | York R | York F1 | York det/img | Wireframe R | Wireframe det/img |
|:-----------------|:---------|-------:|-------:|--------:|-------------:|------------:|------------------:|
| LsdEL QFSt Odd   | fast     | 0.896 | 0.251 | 0.379 |   104 | 0.367 |    68 |
| LsdEL QFSt Odd   | balanced | 0.771 | 0.532 | 0.621 |   364 | 0.593 |   191 |
| LsdEL QFSt Odd   | accurate | 0.603 | 0.702 | 0.639 |  2119 | 0.704 |  1315 |
| LsdEL SQ Odd     | fast     | 0.859 | 0.251 | 0.377 |   144 | 0.341 |    86 |
| LsdEL SQ Odd     | balanced | 0.750 | 0.503 | 0.595 |   363 | 0.591 |   195 |
| LsdEL SQ Odd     | accurate | 0.590 | 0.734 | 0.647 |  1440 | 0.751 |   828 |
| LsdEL SQF Odd    | fast     | 0.861 | 0.238 | 0.363 |   123 | 0.332 |    73 |
| LsdEL SQF Odd    | balanced | 0.723 | 0.486 | 0.576 |   365 | 0.575 |   196 |
| LsdEL SQF Odd    | accurate | 0.615 | 0.669 | 0.632 |  1705 | 0.694 |  1028 |
| LsdEL SQLGF Odd  | fast     | 0.866 | 0.219 | 0.339 |   131 | 0.314 |    80 |
| LsdEL SQLGF Odd  | balanced | 0.718 | 0.466 | 0.557 |   372 | 0.530 |   171 |
| LsdEL SQLGF Odd  | accurate | 0.553 | 0.688 | 0.607 |  1598 | 0.703 |   830 |
| LsdEL QFSt Even  | fast     | 0.882 | 0.252 | 0.380 |    83 | 0.341 |    51 |
| LsdEL QFSt Even  | balanced | 0.776 | 0.492 | 0.594 |   355 | 0.541 |   200 |
| LsdEL QFSt Even  | accurate | 0.612 | 0.666 | 0.630 |  1391 | 0.663 |   864 |
| LsdEL SQ Even    | fast     | 0.894 | 0.231 | 0.355 |    88 | 0.326 |    55 |
| LsdEL SQ Even    | balanced | 0.781 | 0.475 | 0.583 |   356 | 0.548 |   193 |
| LsdEL SQ Even    | accurate | 0.628 | 0.642 | 0.624 |  1717 | 0.673 |  1063 |
| LsdEL SQF Even   | fast     | 0.884 | 0.217 | 0.338 |    90 | 0.304 |    52 |
| LsdEL SQF Even   | balanced | 0.776 | 0.437 | 0.552 |   322 | 0.501 |   157 |
| LsdEL SQF Even   | accurate | 0.602 | 0.592 | 0.591 |  1396 | 0.604 |   739 |
| LsdEL SQLGF Even | fast     | 0.892 | 0.226 | 0.349 |    92 | 0.330 |    56 |
| LsdEL SQLGF Even | balanced | 0.768 | 0.452 | 0.561 |   356 | 0.537 |   192 |
| LsdEL SQLGF Even | accurate | 0.594 | 0.638 | 0.607 |  1284 | 0.675 |   775 |
| LsdEL PCLG       | fast     | 0.936 | 0.217 | 0.342 |    97 | 0.355 |    65 |
| LsdEL PCLG       | balanced | 0.787 | 0.433 | 0.551 |   375 | 0.552 |   201 |
| LsdEL PCLG       | accurate | 0.680 | 0.524 | 0.585 |  1208 | 0.616 |   654 |
| LsdEL PCSQ       | fast     | 0.855 | 0.160 | 0.263 |    50 | 0.252 |    35 |
| LsdEL PCSQ       | balanced | 0.565 | 0.313 | 0.392 |   426 | 0.406 |   307 |
| LsdEL PCSQ       | accurate | 0.431 | 0.368 | 0.384 |  1352 | 0.448 |  1003 |
| LsdEL PCLSq      | fast     | 0.904 | 0.183 | 0.292 |    77 | 0.280 |    47 |
| LsdEL PCLSq      | balanced | 0.754 | 0.346 | 0.466 |   363 | 0.425 |   180 |
| LsdEL PCLSq      | accurate | 0.582 | 0.453 | 0.503 |  1163 | 0.510 |   619 |
| LsdEL PCLSqf     | fast     | 0.882 | 0.170 | 0.274 |    74 | 0.285 |    49 |
| LsdEL PCLSqf     | balanced | 0.705 | 0.331 | 0.442 |   361 | 0.436 |   204 |
| LsdEL PCLSqf     | accurate | 0.551 | 0.422 | 0.471 |  1167 | 0.506 |   696 |
| LsdEL SUSAN      | fast     | 0.857 | 0.161 | 0.261 |    71 | 0.221 |    41 |
| LsdEL SUSAN      | balanced | 0.747 | 0.328 | 0.448 |   332 | 0.372 |   190 |
| LsdEL SUSAN      | accurate | 0.611 | 0.464 | 0.518 |  1575 | 0.480 |  1004 |
| LsdEL RMG        | fast     | 0.827 | 0.159 | 0.257 |   103 | 0.215 |    60 |
| LsdEL RMG        | balanced | 0.629 | 0.340 | 0.432 |   380 | 0.358 |   222 |
| LsdEL RMG        | accurate | 0.506 | 0.528 | 0.508 |  3025 | 0.507 |  1984 |
| LsdEL RCMG       | fast     | 0.826 | 0.167 | 0.269 |    91 | 0.228 |    51 |
| LsdEL RCMG       | balanced | 0.660 | 0.336 | 0.437 |   368 | 0.360 |   217 |
| LsdEL RCMG       | accurate | 0.517 | 0.515 | 0.506 |  2487 | 0.508 |  1606 |

With the "balanced" preset of `LsdEL`, whose thresholds suit the Sobel gradient, the
variants reach these scores instead:

| Detector         | York F1, preset of LsdEL | det/img | York F1, own preset | det/img |
|:-----------------|-------------------------:|--------:|--------------------:|--------:|
| LsdEL QFSt Odd   | 0.484 |   142 | 0.621 |   364 |
| LsdEL SQ Odd     | 0.585 |   359 | 0.595 |   363 |
| LsdEL SQF Odd    | 0.550 |   315 | 0.576 |   365 |
| LsdEL SQLGF Odd  | 0.535 |   352 | 0.557 |   372 |
| LsdEL QFSt Even  | 0.356 |    62 | 0.594 |   355 |
| LsdEL SQ Even    | 0.398 |    97 | 0.583 |   356 |
| LsdEL SQF Even   | 0.340 |    80 | 0.552 |   322 |
| LsdEL SQLGF Even | 0.404 |   109 | 0.561 |   356 |
| LsdEL PCLG       | 0.275 |    38 | 0.551 |   375 |
| LsdEL PCSQ       | 0.228 |    38 | 0.392 |   426 |
| LsdEL PCLSq      | 0.142 |    17 | 0.466 |   363 |
| LsdEL PCLSqf     | 0.145 |    19 | 0.442 |   361 |
| LsdEL SUSAN      | 0.179 |    33 | 0.448 |   332 |
| LsdEL RMG        | 0.197 |    47 | 0.432 |   380 |
| LsdEL RCMG       | 0.118 |    22 | 0.437 |   368 |

- `QFSt Odd` is the best variant with an F1 of 0.62, a little above `LsdEL` itself
  (0.60). `SQ Odd` and `QFSt Even` reach the F1 of `LsdEL`.
- `SQ Odd`, `SQF Odd` and `SQLGF Odd` lose at most 0.03 with the preset of `LsdEL`. All
  others need thresholds of their own: most of them find next to nothing with it.
- `PCSQ`, `PCLSq`, `PCLSqf`, `SUSAN`, `RMG` and `RCMG` stay below an F1 of 0.47 with
  "balanced".
- "balanced" of `PCSQ` gives 426 lines per image here. The limit of 400 held on the
  photos of the search.

### Former Presets

The "balanced" presets before and after they were tuned again, scored with the present
code and annotation, so that only the presets differ (York Urban, 51 test photos,
measured 2026-12-28). Each cell gives precision / recall / F1 and the lines per photo.
[120](https://github.com/waterben/LineExtraction/pull/120) corrected the pixel positions
of the annotation and tuned all presets on York Urban's own annotation, which marks
only lines of three directions.
[130](https://github.com/waterben/LineExtraction/pull/130) tuned them again on photos
with every line marked, with at most 400 lines per photo for "balanced".

| Detector | Before 120 | After 120 | Now |
|:---|---:|---:|---:|
| LsdCC | 0.780 / 0.655 / 0.705, 465 | 0.900 / 0.393 / 0.537, 160 | 0.799 / 0.618 / 0.690, 375 |
| LsdCP | 0.746 / 0.640 / 0.681, 518 | 0.920 / 0.386 / 0.532, 134 | 0.849 / 0.568 / 0.673, 366 |
| LsdBurns | 0.736 / 0.561 / 0.626, 842 | 0.885 / 0.402 / 0.543, 142 | 0.787 / 0.602 / 0.675, 361 |
| LsdFBW | 0.836 / 0.555 / 0.658, 630 | 0.909 / 0.389 / 0.533, 150 | 0.815 / 0.601 / 0.684, 365 |
| LsdFGioi | 0.827 / 0.641 / 0.713, 528 | 0.894 / 0.415 / 0.553, 120 | 0.856 / 0.605 / 0.701, 356 |
| LsdEDLZ | 0.839 / 0.466 / 0.588, 189 | 0.919 / 0.373 / 0.519, 167 | 0.832 / 0.567 / 0.667, 364 |
| LsdEL | 0.583 / 0.755 / 0.651, 1698 | 0.804 / 0.351 / 0.480, 180 | 0.777 / 0.492 / 0.596, 389 |
| LsdEP | 0.600 / 0.752 / 0.661, 1651 | 0.829 / 0.367 / 0.500, 217 | 0.780 / 0.508 / 0.608, 388 |
| LsdHoughP | 0.574 / 0.143 / 0.224, 124 | 0.675 / 0.259 / 0.358, 195 | 0.584 / 0.350 / 0.414, 339 |

The presets of 120 kept few lines: the search counted most real lines as wrong, and so
chose thresholds that are too strict. The present ones recall more at a lower precision.
The presets before 120 score a higher F1 than the present ones for five of the nine
detectors, but with more lines, up to 1,698 for `LsdEL`.

The variants of `LsdEL` got presets of their own with
[128](https://github.com/waterben/LineExtraction/pull/128), which 130 tuned again. F1
and lines per photo:

| Variant | After 128 | Now |
|:---|---:|---:|
| QFSt Odd | 0.456, 111 | 0.621, 364 |
| SQ Odd | 0.490, 187 | 0.595, 363 |
| SQF Odd | 0.426, 137 | 0.576, 365 |
| SQLGF Odd | 0.442, 165 | 0.557, 372 |
| QFSt Even | 0.460, 128 | 0.594, 355 |
| SQ Even | 0.382, 94 | 0.583, 356 |
| SQF Even | 0.434, 142 | 0.552, 322 |
| SQLGF Even | 0.438, 124 | 0.561, 356 |
| PCLG | 0.441, 132 | 0.551, 375 |
| PCSQ | 0.286, 62 | 0.392, 426 |
| PCLSq | 0.304, 94 | 0.466, 363 |
| PCLSqf | 0.292, 82 | 0.442, 361 |
| SUSAN | 0.375, 150 | 0.448, 332 |
| RMG | 0.292, 123 | 0.432, 380 |
| RCMG | 0.276, 105 | 0.437, 368 |

### Image Property Analysis (102 images)

What `ImageAnalyzer` measures on all 102 photos, each value from 0 to 1. The adaptive
profile starts from these. The photos are those of `setup_york_urban_lines.sh`.
`setup_york_urban.sh` holds the same scenes as other JPEG files, on which the
mean noise level is 0.34 instead of 0.29. The other three means differ by 0.001 or
less.

| Property      |  Mean  |  Std   |  Min   |  Max   | Median |
|:--------------|-------:|-------:|-------:|-------:|-------:|
| contrast      | 0.4750 | 0.0811 | 0.2249 | 0.7355 | 0.4740 |
| noise_level   | 0.2926 | 0.1726 | 0.0494 | 0.8401 | 0.2471 |
| edge_density  | 0.3817 | 0.0645 | 0.2042 | 0.5363 | 0.3801 |
| dynamic_range | 0.7661 | 0.1089 | 0.3843 | 0.9765 | 0.7824 |

### Aggregate Results

All numbers are computed over 51 images per (detector, strategy) pair.

| Detector   | Strategy | mP    | mR    | mF1   | σF1   | mdF1  | det/img | ms/img |
|:-----------|:---------|------:|------:|------:|------:|------:|--------:|-------:|
| LsdFGioi   | profile  | 0.856 | 0.605 | 0.701 | 0.092 | 0.712 |  356.2 |  71.0 |
| LsdFGioi   | adaptive | 0.857 | 0.601 | 0.699 | 0.095 | 0.712 |  349.9 |  66.1 |
| LsdCC      | adaptive | 0.800 | 0.617 | 0.690 | 0.085 | 0.696 |  370.8 |   8.2 |
| LsdCC      | profile  | 0.799 | 0.618 | 0.690 | 0.085 | 0.696 |  374.9 |   6.4 |
| LsdFBW     | profile  | 0.815 | 0.601 | 0.684 | 0.089 | 0.684 |  365.1 |  15.5 |
| LsdFBW     | adaptive | 0.816 | 0.598 | 0.682 | 0.091 | 0.684 |  357.9 |  17.1 |
| LsdFGioi   | default  | 0.844 | 0.576 | 0.675 | 0.094 | 0.693 |  724.8 |  91.0 |
| LsdBurns   | profile  | 0.787 | 0.602 | 0.675 | 0.084 | 0.680 |  361.2 |  12.3 |
| LsdCP      | profile  | 0.849 | 0.568 | 0.673 | 0.093 | 0.687 |  366.0 |   6.9 |
| LsdBurns   | adaptive | 0.789 | 0.599 | 0.673 | 0.086 | 0.680 |  353.4 |  10.9 |
| LsdCP      | adaptive | 0.852 | 0.566 | 0.672 | 0.096 | 0.687 |  357.9 |   6.8 |
| LsdEDLZ    | profile  | 0.832 | 0.567 | 0.667 | 0.090 | 0.676 |  363.6 |  15.7 |
| LsdEDLZ    | adaptive | 0.832 | 0.566 | 0.666 | 0.091 | 0.676 |  361.6 |  15.4 |
| LsdEDLZ    | default  | 0.660 | 0.666 | 0.657 | 0.071 | 0.653 |  721.8 |  20.8 |
| LsdCP      | default  | 0.556 | 0.779 | 0.643 | 0.067 | 0.646 | 1711.7 |  12.0 |
| LsdCC      | default  | 0.550 | 0.787 | 0.642 | 0.067 | 0.644 | 1769.5 |  13.9 |
| LsdFBW     | default  | 0.554 | 0.759 | 0.635 | 0.066 | 0.640 | 1765.3 |  33.9 |
| LsdEP      | profile  | 0.780 | 0.508 | 0.608 | 0.104 | 0.624 |  388.0 |   7.1 |
| LsdEP      | adaptive | 0.782 | 0.507 | 0.608 | 0.106 | 0.624 |  381.3 |   5.6 |
| LsdEL      | profile  | 0.777 | 0.492 | 0.596 | 0.104 | 0.605 |  389.1 |   5.2 |
| LsdEL      | adaptive | 0.778 | 0.492 | 0.596 | 0.104 | 0.605 |  384.6 |   5.2 |
| LsdEP      | default  | 0.407 | 0.805 | 0.535 | 0.075 | 0.534 | 4153.7 |  12.9 |
| LsdEL      | default  | 0.391 | 0.817 | 0.523 | 0.075 | 0.524 | 4356.2 |  12.5 |
| LsdBurns   | default  | 0.364 | 0.799 | 0.496 | 0.075 | 0.500 | 9430.7 |  52.2 |
| LsdHoughP  | adaptive | 0.590 | 0.348 | 0.415 | 0.120 | 0.417 |  327.7 |  24.0 |
| LsdHoughP  | profile  | 0.584 | 0.350 | 0.414 | 0.121 | 0.417 |  338.5 |  24.4 |
| LsdHoughP  | default  | 0.140 | 0.305 | 0.188 | 0.068 | 0.172 | 2902.8 |  84.1 |

**Legend:**
mP = mean precision, mR = mean recall, mF1 = mean F1 (macro-averaged over images),
σF1 = std-dev of F1, mdF1 = median F1,
det/img = mean detections per image, ms/img = mean detection time per image.
The times of `LsdFBW` are those of presets a little different from the current ones.

### Neutral Profile against Defaults

| Detector   | F1, default | det/img | F1, profile | det/img |
|:-----------|------------:|--------:|------------:|--------:|
| LsdFGioi   | 0.675 |    725 | 0.701 |  356 |
| LsdCC      | 0.642 |   1770 | 0.690 |  375 |
| LsdFBW     | 0.635 |   1765 | 0.684 |  365 |
| LsdBurns   | 0.496 |   9431 | 0.675 |  361 |
| LsdCP      | 0.643 |   1712 | 0.673 |  366 |
| LsdEDLZ    | 0.657 |    722 | 0.667 |  364 |
| LsdEP      | 0.535 |   4154 | 0.608 |  388 |
| LsdEL      | 0.523 |   4356 | 0.596 |  389 |
| LsdHoughP  | 0.188 |   2903 | 0.414 |  338 |

### Wireframe

The recall of the three strategies on 50 images of the **Wireframe** dataset, by
length as above. The dataset took no part in the search. The defaults of most
detectors find more, but with four to twenty times as many lines.

| Detector   | R, default | det/img | R, profile | det/img | R, adaptive | det/img |
|:-----------|-----------:|--------:|-----------:|--------:|------------:|--------:|
| LsdCC      | 0.767 |  930.4 | 0.662 |  208.3 | 0.656 |  198.2 |
| LsdCP      | 0.760 |  899.7 | 0.612 |  196.4 | 0.603 |  182.2 |
| LsdBurns   | 0.794 | 4715.2 | 0.659 |  216.1 | 0.653 |  202.6 |
| LsdFBW     | 0.772 | 1011.9 | 0.665 |  216.4 | 0.659 |  204.4 |
| LsdFGioi   | 0.658 |  426.3 | 0.666 |  226.2 | 0.659 |  213.8 |
| LsdEDLZ    | 0.677 |  372.6 | 0.618 |  211.4 | 0.613 |  202.3 |
| LsdEL      | 0.787 | 2367.9 | 0.541 |  189.5 | 0.536 |  181.8 |
| LsdEP      | 0.776 | 2254.3 | 0.563 |  190.0 | 0.556 |  181.2 |
| LsdHoughP  | 0.338 | 1355.0 | 0.440 |  169.9 | 0.440 |  164.7 |

## Key Findings

1. **The neutral profile is the "balanced" preset**, which `DetectorProfile` starts
   from. For six detectors it finds 57 % to 62 % of the marked length, and 79 % to 86 %
   of what it finds lies on marked lines. `LsdEL` and `LsdEP` find half, and `LsdHoughP`
   a third at a precision of 0.58.

2. **Every detector gains over its defaults, with fewer lines.** `LsdEDLZ` and
   `LsdFGioi` have good defaults and gain 0.01 and 0.03 in F1 with half the lines.
   `LsdBurns` gains 0.18 and returns 361 lines instead of 9,431.

3. **Adapting to the image changes little on these photos.** The mean F1 of all
   detectors is 0.634 neutral and 0.633 adaptive.
   `DetectorProfile.from_image` leaves a usual photo at the presets and only moves
   away from them for unusual contrast, noise, edge density or dynamic range.

4. **LsdFGioi, LsdCC and LsdFBW are the strongest detectors**, with an F1 of 0.68 to
   0.70 at about 370 lines. `LsdBurns`, `LsdCP` and `LsdEDLZ` follow within 0.02.
   `LsdCC` needs a tenth of the time of `LsdFGioi`.

5. **LsdHoughP performs poorly across all strategies**, with an F1 of 0.42 at best.

6. **The presets carry over to Wireframe**, whose photos show rooms instead of
   streets: "balanced" finds more than half and up to 68 % of the marked length there
   for all detectors but `LsdHoughP`, with about 200 lines per image.

## How to reproduce

Fetch the photos and the annotation that marks every line, and Wireframe for the
second test:

```bash
./tools/scripts/setup_york_urban_lines.sh
./tools/scripts/setup_wireframe.sh
D=$PWD/resources/datasets
YORK="--ground-truth $D/ground_truth/york_urban_lines_test_gt.csv \
    --image-dir $D/YorkUrban/images --measure coverage"
WIREFRAME="--ground-truth $D/ground_truth/wireframe_gt.csv \
    --image-dir $D/Wireframe/images --measure coverage"
PRESETS=$PWD/resources/presets/lsd_presets.json
```

The three strategies, scored and timed, and the recall on 50 Wireframe photos:

```bash
bazel run -c opt //evaluation/python:detector_statistics -- $YORK
bazel run -c opt //evaluation/python:detector_statistics -- $WIREFRAME --max-images 50
```

The image properties:

```bash
bazel run -c opt //evaluation/python:detector_statistics -- \
    --ground-truth $D/ground_truth/york_urban_lines_gt.csv \
    --image-dir $D/YorkUrban/images --properties-only
```

The search of the presets:

```bash
bazel run -c opt //evaluation/python:optimize_presets -- \
    --ground-truth $D/ground_truth/york_urban_lines_train_gt.csv \
    --image-dir $D/YorkUrban/images \
    --measure coverage --max-lines 400 \
    --samples 500 --jobs 4 --output $PRESETS
```

The tables of the presets and of the `LsdEL` variants: the York Urban columns, the
Wireframe columns, and the variants with the preset of `LsdEL`:

```bash
bazel run -c opt //evaluation/python:optimize_presets -- $YORK --jobs 4 --score $PRESETS
bazel run -c opt //evaluation/python:optimize_presets -- $WIREFRAME --jobs 4 --score $PRESETS
bazel run -c opt //evaluation/python:optimize_presets -- $YORK --jobs 4 --score $PRESETS \
    --preset-of LsdEL
```

The former presets are those of earlier commits, scored with the present code. "Before
120" and "After 120" are the nine detectors, "After 128" the variants:

```bash
git show 90111da1^:resources/presets/lsd_presets.json > /tmp/before_120.json
git show 90111da1:resources/presets/lsd_presets.json > /tmp/after_120.json
git show 3c966eea:resources/presets/lsd_presets.json > /tmp/after_128.json
for file in before_120 after_120 after_128; do
  bazel run -c opt //evaluation/python:optimize_presets -- $YORK --jobs 4 \
      --score /tmp/$file.json
done
```
