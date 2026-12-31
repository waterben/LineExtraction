---
question: How many line matches between two views are right, and what did the rewrites of the matchers change?
answer: The pairwise matcher is now 4 to 8 times as fast as before the rewrites and finds lines again in rotated views, where it found 7 % to 13 % at 45° and 90°. The rotation filter now rejects 69 % to 83 % of the wrong pairs, more in every case than the filter before the rewrite.
measured: 2026-12-31
machine: 4 cores of an Intel Xeon at 2.1 GHz, built with -c opt, one thread
data: BSDS500 validation set (100 photos) with changed copies, the 15 training pairs of Middlebury at quarter size, and the 102 York Urban photos for the larger movements
program: evaluation/changes/src/line_matching_eval.cpp
---
# Line Matching Report

Each photo is matched against a copy of itself that is shifted, turned, scaled or
tilted by a known homography, and the two images of each Middlebury pair against each
other with their disparity maps as the truth. Segments come from `LsdCC`, at least
15 px long: 43,572 in the first views of all pairs, the same for every version. A match
is right if the first segment, carried into the second image, lies on its partner
within 3 px and 5°, running the same way, and overlaps it.

- **Precision** is the share of the matches that are right.
- **Found** is the share of the lines with a partner that are matched to it.

The versions:

| Version | State of the library | Change after it |
|---|---|---|
| A | `f710dba5`, before [104](https://github.com/waterben/LineExtraction/pull/104) | fixes of the stereo and motion matchers |
| B | `3f72cd01`, after 104 | [117](https://github.com/waterben/LineExtraction/pull/117), the pairwise matcher and the rotation filter written new |
| C | `58c48383`, after 117 | [127](https://github.com/waterben/LineExtraction/pull/127), the pairwise matcher again |
| now | December 2026, the rotation filter as of 2026-12-31 | |

## Results

### Pairwise matcher

Precision / found:

| Case | A | B | C | now |
|---|---:|---:|---:|---:|
| shift 4 px | 0.999 / 0.994 | 0.999 / 0.994 | 0.999 / 0.991 | 0.999 / 0.995 |
| shift 40 px | 0.994 / 0.949 | 0.993 / 0.950 | 0.997 / 0.946 | 0.994 / 0.951 |
| rotated 3° | 0.884 / 0.793 | 0.885 / 0.920 | 0.938 / 0.866 | 0.895 / 0.930 |
| rotated 10° | 0.833 / 0.371 | 0.866 / 0.892 | 0.924 / 0.849 | 0.878 / 0.904 |
| rotated 45° | 0.787 / 0.125 | 0.859 / 0.875 | 0.914 / 0.841 | 0.871 / 0.885 |
| rotated 90° | 0.764 / 0.065 | 0.958 / 0.920 | 0.981 / 0.912 | 0.961 / 0.924 |
| scaled by 0.8 | 0.777 / 0.701 | 0.785 / 0.698 | 0.851 / 0.663 | 0.789 / 0.702 |
| tilted | 0.852 / 0.847 | 0.856 / 0.854 | 0.917 / 0.817 | 0.866 / 0.867 |
| stereo pairs | 0.776 / 0.570 | 0.781 / 0.621 | 0.823 / 0.552 | 0.784 / 0.678 |

Milliseconds per pair of images, measured on 2026-12-28:

| Case | A | B | C | now |
|---|---:|---:|---:|---:|
| shift 4 px | 23.8 | 22.5 | 14.9 | 4.8 |
| rotated 10° | 18.4 | 18.7 | 11.3 | 3.4 |
| stereo pairs | 162.2 | 155.1 | 57.2 | 19.2 |

### Stereo matcher

On the Middlebury pairs:

| Setting | A matches / precision / found | now |
|---|---:|---:|
| default | 5,543 / 0.760 / 0.732 | 5,543 / 0.760 / 0.732 |
| largest descriptor distance 5,000 | 5,543 / 0.760 / 0.732, the setting was ignored | 4,721 / 0.792 / 0.650 |

### Motion matcher

The matcher is told the true movement of the shifted copy:

| Case | A precision / found | now |
|---|---:|---:|
| shift 4 px | 1.000 / 0.971 | 1.000 / 0.971 |
| shift 40 px | 0.999 / 0.978 | 0.998 / 0.978 |
| shift 40 px, largest distance 40 px | 0.999 / 0.978, the setting was ignored | 0.999 / 0.973 |

[113](https://github.com/waterben/LineExtraction/pull/113) keeps line sampling inside
the image. On larger movements, two views cut out of each of the 102 York Urban photos,
each with noise of 5 gray values, matched with the true movement:

| Movement | Stopped before | Right / precision before | Stopped now | Right / precision now |
|---|---:|---:|---:|---:|
| 20 px, four directions | 0 | 71,617 / 0.910 | 0 | 71,530 / 0.907 |
| (-100, -60) px | 0 | 13,134 / 0.882 | 0 | 12,968 / 0.884 |
| (100, 60) px | 102 | none | 0 | 12,731 / 0.886 |
| (100, -60) px | 102 | none | 0 | 12,751 / 0.885 |
| (-100, 60) px | 100 | 205 / 0.823 | 0 | 12,515 / 0.882 |

"Stopped" counts the photos on which the matcher ended with an error. Before is commit
`97eb9d9e`.

### Rotation filter

Share of the right pairs it keeps / of the wrong pairs it rejects, and the images on
which it took a wrong rotation:

| Case | before 117 | after 117 | now |
|---|---:|---:|---:|
| shift 4 px | 0.999 / 0.783 / 0 | 0.999 / 0.783 / 0 | 0.999 / 0.825 / 0 |
| shift 40 px | 0.999 / 0.778 / 0 | 0.999 / 0.738 / 0 | 0.999 / 0.815 / 0 |
| rotated 3° | 0.997 / 0.754 / 0 | 0.994 / 0.680 / 1 | 0.997 / 0.788 / 0 |
| rotated 10° | 0.996 / 0.782 / 0 | 0.964 / 0.698 / 2 | 0.989 / 0.791 / 1 |
| rotated 45° | 0.986 / 0.546 / 1 | 0.989 / 0.359 / 1 | 0.995 / 0.695 / 0 |
| rotated 90° | 0.978 / 0.738 / 2 | 0.998 / 0.568 / 0 | 0.984 / 0.766 / 1 |
| scaled by 0.8 | 0.991 / 0.737 / 0 | 0.978 / 0.521 / 2 | 0.983 / 0.743 / 1 |
| tilted | 0.995 / 0.774 / 0 | 0.995 / 0.635 / 0 | 0.994 / 0.780 / 0 |
| stereo pairs (15) | 0.982 / 0.824 / 0 | 0.982 / 0.824 / 0 | 0.982 / 0.834 / 0 |

The filter after 117 did not use the rotation where a clearly different one fitted
nearly as well, as with the right angles of buildings, and then only compared the
lengths. It now keeps every rotation that fits nearly as well, whether it is close to
the best one or not, and rejects the pairs that fit none of them. It also allows 15°
around a rotation instead of 22.5°, and takes a rotation as fitting nearly as well
from a ratio of the histogram distances of 0.85 instead of 0.9. Those two values were chosen on the 102 York Urban photos, not on the photos
of this table:

| York Urban, mean over the nine cases | Right pairs kept | Wrong pairs rejected | Wrong rotations |
|---|---:|---:|---:|
| after 117 | 0.979 | 0.642 | 3 |
| now | 0.980 | 0.756 | 2 |

## Reading

- The rewrites made rotated matching work: before, the pairwise matcher found 37 % of
  the lines of a view turned by 10° and 7 % at 90°.
- The matcher of 127 finds more lines than the one of 117 with a little less precision,
  at a third of the time.
- The rotation filter rejects more wrong pairs than before 117 in every case, and keeps
  about as many right ones. It is used in `reconstruct_lines_stereo` and in front of a brute-force matcher.

## How to reproduce

The photos are BSDS500, which Bazel fetches. The Middlebury pairs and their
disparity maps come from `./tools/scripts/setup_mdb_dataset.sh`.

```bash
bazel run -c opt //evaluation/changes:line_matching_eval -- \
    --middlebury $PWD/resources/datasets/MDB/MiddEval3-Q \
    --disparity $PWD/resources/datasets/MDB/MiddEval3-Q
```

The program uses the public classes alone, so the values of the older versions are those
of the same program built at their commits. For C:

```bash
data=$PWD/resources/datasets/MDB/MiddEval3-Q
./tools/scripts/benchmark_at_commit.sh 58c48383 \
    //evaluation/changes:line_matching_eval -- --middlebury $data --disparity $data
```

Before 117 the pairwise matcher needs ARPACK and SuperLU, and linking needs the system's
ARPACK, LAPACK and BLAS (`libarpack2-dev`, `liblapack-dev` and `libblas-dev` on Ubuntu).
For B, and with `f710dba5` for A:

```bash
./tools/scripts/benchmark_at_commit.sh \
    --overlay evaluation/changes \
    --overlay evaluation/changes/old/line_matching.BUILD:evaluation/changes/BUILD.bazel \
    3f72cd01 //evaluation/changes:line_matching_eval -- --middlebury $data --disparity $data
```

The York Urban values of the rotation filter come from the same program with the
photos of `./tools/scripts/setup_york_urban_lines.sh`, "after 117" at commit
`c35ba982`:

```bash
data=$PWD/resources/datasets/MDB/MiddEval3-Q
york="--photos $PWD/resources/datasets/YorkUrban/images"
bazel run -c opt //evaluation/changes:line_matching_eval -- --middlebury $data --disparity $data $york
./tools/scripts/benchmark_at_commit.sh --no-overlay c35ba982 \
    //evaluation/changes:line_matching_eval -- --middlebury $data --disparity $data $york
```

The larger movements of the motion matcher come from two views cut out of each York
Urban photo, which `./tools/scripts/setup_york_urban_lines.sh` downloads:

```bash
photos=$PWD/resources/datasets/YorkUrban/images
bazel run -c opt //evaluation/changes:line_matching_eval -- --motion-crops $photos
./tools/scripts/benchmark_at_commit.sh \
    --overlay evaluation/changes \
    --overlay evaluation/changes/old/line_matching.BUILD:evaluation/changes/BUILD.bazel \
    97eb9d9e //evaluation/changes:line_matching_eval -- --motion-crops $photos
```
