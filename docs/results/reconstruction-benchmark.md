---
question: How many 3D lines does the stereo reconstruction build, and how right is their depth?
answer: On ten Middlebury scenes it keeps 4,371 lines, and 85 % of those whose true depth is known lie within 5 % of it. Without the cross check it keeps 4,704, of which 81 % do. Before a fix of the pairing of the matches it kept 436, of which 19 % did.
measured: 2026-12-31
machine: 4 cores of an Intel Xeon at 2.3 GHz, built with -c opt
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

All ten scenes, without the [ratio test](#the-ratio-test) and the
[cross check](#the-cross-check). The values "now" are those of the present library, the
rotation filter included. Lines are those kept with a reprojection error below 10 px. The error
columns are over all matches, before that filter: the mean over the scenes of each
scene's median.

| Triangulation | Lines before | Lines now | Error of all matches before | now | Depth within 5 % before | now |
|---|---:|---:|---:|---:|---:|---:|
| midpoint | 436 | 5,727 | 106.8 px | 3.1 px | 19.0 % of 420 | 75.0 % of 5,407 |
| plane | 442 | 5,711 | 97.8 px | 3.2 px | 18.7 % of 427 | 75.2 % of 5,393 |
| opencv | 436 | 5,727 | 100.7 px | 3.1 px | 19.0 % of 420 | 75.0 % of 5,407 |

Without the filter by the reprojection error (midpoint): before 5.9 % of 2,066 lines
had the right depth, now 67.7 % of 7,318.

Per scene, midpoint:

| Scene | Matches before | Lines before | Depth within 5 % before | Matches now | Lines now | Depth within 5 % now |
|---|---:|---:|---:|---:|---:|---:|
| Adirondack | 113 | 20 | 6 of 20 | 580 | 420 | 304 of 419 |
| Jadeplant | 64 | 1 | 0 of 1 | 339 | 231 | 138 of 231 |
| Motorcycle | 245 | 62 | 2 of 62 | 1,177 | 876 | 661 of 863 |
| Piano | 170 | 12 | 1 of 11 | 708 | 526 | 340 of 496 |
| Pipes | 127 | 14 | 2 of 13 | 612 | 398 | 211 of 390 |
| Playroom | 205 | 21 | 12 of 20 | 888 | 644 | 478 of 607 |
| Playtable | 104 | 29 | 0 of 28 | 695 | 539 | 418 of 532 |
| Recycle | 237 | 68 | 30 of 68 | 895 | 636 | 506 of 622 |
| Shelves | 413 | 80 | 6 of 71 | 1,345 | 1,001 | 643 of 811 |
| Vintage | 600 | 129 | 21 of 126 | 621 | 456 | 356 of 436 |

A table stored earlier had a median error of 125 px for Adirondack. It was made with a
version before the pairs that the rotation filter rejects were dropped, and was removed.

## The ratio test

The helper took a `ratio_threshold` it did not apply. It applies it now: a match is
kept if its descriptor distance is at most this share of the second best one. The
tables above were made without it, as `--ratio 1` does. The same ten scenes with the
default of 0.75, without the cross check:

| Triangulation | Lines, off | Lines, 0.75 | Depth within 5 %, off | 0.75 |
|---|---:|---:|---:|---:|
| midpoint | 5,727 | 4,704 | 75.0 % of 5,407 | 81.2 % of 4,442 |
| plane | 5,711 | 4,692 | 75.2 % of 5,393 | 81.3 % of 4,432 |
| opencv | 5,727 | 4,704 | 75.0 % of 5,407 | 81.2 % of 4,442 |

Without the filter by the reprojection error (midpoint), 67.7 % of 7,318 lines had
the right depth without the test and 75.8 % of 5,686 with it.

The test drops right matches too: about 3,600 lines are at the right depth where
about 4,050 were. `ratio_threshold=1` switches it off.

## The cross check

The stereo filter allows any positive disparity, and a reprojection into the left
image cannot find a wrong match. The helper now keeps a match only if its left line is
also the closest candidate of its right line, as the `stereo` matcher of
`lsfm_analyzer.Pair` does. Without it, a right line could be in several matches.
Midpoint, without and with the check:

| Ratio test | Lines, off | Lines, on | Depth within 5 %, off | on | Lines at the right depth, off | on |
|---|---:|---:|---:|---:|---:|---:|
| 0.75 (default) | 4,704 | 4,371 | 81.2 % of 4,442 | 85.1 % of 4,129 | 3,606 | 3,515 |
| off | 5,727 | 4,886 | 75.0 % of 5,407 | 83.5 % of 4,618 | 4,055 | 3,858 |

With the default ratio test, the check drops 333 lines, of which 91 were at the right
depth. Plane and OpenCV triangulation give the same picture: 85.3 % of 4,120 and
85.1 % of 4,129 lines. Without the filter by the reprojection error, the check raises
the share from 75.8 % to 81.7 % of 4,896 lines, and from 67.7 % to 80.0 % of 5,526
without the ratio test. `cross_check=False` switches it off.

## Reading

- The large errors came from the pairing, not from the triangulation: the three
  methods agree before and after.
- With the ratio test and the cross check, 15 % of the kept lines are still more than
  5 % off in depth. A wrong match that is the best of both its lines passes: the filter
  of the helper allows any positive disparity.
- Lines that run along the rows of the images give no depth with two cameras side by
  side.

## How to reproduce

```bash
./tools/scripts/setup_mdb_dataset.sh
```

It fetches the pairs and the disparity maps of the training scenes. Then:

```bash
bazel run -c opt //evaluation/python:reconstruction_benchmark -- \
    --scenes Adirondack Jadeplant Motorcycle Piano Pipes Playroom Playtable Recycle Shelves Vintage \
    --methods midpoint plane opencv --ground-truth $PWD/resources/datasets/MDB/MiddEval3-H
```

`--ratio 1` switches the ratio test off, `--no-cross-check` the cross check and
`--max-reproj 1e12` the filter by the reprojection error. The first tables are those of
`--ratio 1 --no-cross-check`. The values
before the fix of the pairing are those of the same program against the library at the
commit before it, `24264d30`:

```bash
./tools/scripts/benchmark_at_commit.sh \
    --overlay evaluation/python/tools/reconstruction_benchmark.py \
    24264d30 //evaluation/python:reconstruction_benchmark -- \
    --scenes Adirondack Jadeplant Motorcycle Piano Pipes Playroom Playtable Recycle Shelves Vintage \
    --methods midpoint plane opencv --ratio 1 \
    --ground-truth $PWD/resources/datasets/MDB/MiddEval3-H
```
