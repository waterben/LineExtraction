---
question: How many 3D lines does the stereo reconstruction build, and how right is their depth?
answer: On ten Middlebury scenes it keeps 5,861 lines, and 74 % of those whose true depth is known lie within 5 % of it. Before a fix of the pairing of the matches it kept 436, of which 19 % did.
measured: 2026-12-28
machine: 4 cores of an Intel Xeon at 2.1 GHz, built with -c opt
data: Middlebury MiddEval3 training set, ten scenes at half size, with their disparity maps
program: evaluation/python/tools/reconstruction_benchmark.py
---
# 3D Line Reconstruction Benchmark

This runs `reconstruct_lines_stereo` as its benchmark does, at half size. The
[stereo lines report](stereo-lines.md) measures the matchers of `lsfm_analyzer.Pair`
and the same helper at quarter size.

`reconstruct_lines_stereo` detects segments with `LsdCC` in both images of a rectified
pair, matches them by LBD, triangulates each pair and drops the lines whose
reprojection into the left image lies more than 10 px off.

Two scores judge the result:

- **Reprojection error**: the distance between the centers of a left segment and of its
  3D line projected back. The 3D line spans the rows of both segments, so this error
  mostly says how much their ends differ. It does not say how far the line is from
  the truth.
- **Depth within 5 %**: the depth of the 3D line at points along the left segment
  against the disparity map of the scene. A line counts where the map knows at least
  6 of 11 points, and it is right if the median error is below 5 %.

## The pairing of the matches

`BruteForceLBD.best()` leaves out a left segment that has no candidate. The helper took
the position in the result for the number of the left segment, so behind the first
segment without a candidate every match belonged to another line. It takes the number
from the match now ([159](https://github.com/waterben/LineExtraction/pull/159)). The
values before are those of the old line. `evaluation/python/tools/diag_stereo.py` and the notebook
`demo_stereo_reconstruction.ipynb` had the same error.

## Results

All ten scenes. Lines are those kept with a reprojection error below 10 px. The error
columns are over all matches, before that filter: the mean over the scenes of each
scene's median.

| Triangulation | Lines before | Lines now | Error of all matches before | now | Depth within 5 % before | now |
|---|---:|---:|---:|---:|---:|---:|
| midpoint | 436 | 5,861 | 106.8 px | 3.3 px | 19.0 % of 420 | 73.5 % of 5,537 |
| plane | 442 | 5,843 | 97.8 px | 3.3 px | 18.7 % of 427 | 73.6 % of 5,522 |
| opencv | 436 | 5,862 | 100.7 px | 3.3 px | 19.0 % of 420 | 73.4 % of 5,538 |

Without the filter by the reprojection error (midpoint): before 5.9 % of 2,066 lines
had the right depth, now 65.6 % of 7,575.

Per scene, midpoint:

| Scene | Matches before | Lines before | Depth within 5 % before | Matches now | Lines now | Depth within 5 % now |
|---|---:|---:|---:|---:|---:|---:|
| Adirondack | 113 | 20 | 6 of 20 | 602 | 431 | 305 of 430 |
| Jadeplant | 64 | 1 | 0 of 1 | 375 | 255 | 142 of 255 |
| Motorcycle | 245 | 62 | 2 of 62 | 1,240 | 903 | 662 of 890 |
| Piano | 170 | 12 | 1 of 11 | 726 | 534 | 341 of 504 |
| Pipes | 127 | 14 | 2 of 13 | 639 | 410 | 211 of 402 |
| Playroom | 205 | 21 | 12 of 20 | 923 | 662 | 480 of 623 |
| Playtable | 104 | 29 | 0 of 28 | 708 | 544 | 418 of 537 |
| Recycle | 237 | 68 | 30 of 68 | 920 | 651 | 506 of 636 |
| Shelves | 413 | 80 | 6 of 71 | 1,362 | 1,006 | 644 of 815 |
| Vintage | 600 | 129 | 21 of 126 | 638 | 465 | 358 of 445 |

A table stored earlier had a median error of 125 px for Adirondack. It was made with a
version before the pairs that the rotation filter rejects were dropped, and was removed.

## Reading

- The large errors came from the pairing, not from the triangulation: the three
  methods agree before and after.
- About a quarter of the kept lines are still more than 5 % off in depth. The
  helper has no ratio test (`ratio_threshold` is not used), and its filter allows
  any positive disparity, so wrong matches pass. A reprojection into the left image cannot
  find them.
- Lines that run along the rows of the images give no depth with two cameras side by
  side.

## How to reproduce

```bash
./tools/scripts/setup_mdb_dataset.sh
```

The disparity maps are `MiddEval3-GT0-H.zip` of
<https://vision.middlebury.edu/stereo/submit3/>. Then:

```bash
bazel run -c opt //evaluation/python:reconstruction_benchmark -- \
    --methods midpoint plane opencv --ground-truth /path/to/MiddEval3/trainingH
```

`--max-reproj 1e12` switches the filter off. The values before are those of the same
program with the old line in `python/lsfm/reconstruction.py`.
