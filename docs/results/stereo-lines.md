---
question: How well are the lines of a rectified pair matched, and how accurate are the 3D lines made of the matches?
answer: The stereo matcher gets 91 % of its matches right and finds 77 % of the findable lines, with a median depth error of 0.60 %. The defaults were chosen on the same scenes.
measured: 2026-12-28
machine: 4 cores, built with -c opt
data: The 15 training scenes of the Middlebury Stereo Evaluation v3 at quarter size
program: evaluation/python/tools/stereo_lines_report.py
---
# Stereo Line Matching and 3D Lines Report

How well do the matchers of
[`lsfm_analyzer.Pair`](../../python/lsfm_analyzer/README.md#two-pictures-matching-and-3d-lines)
match the lines of a rectified pair, and how accurate are the 3D lines made of
the matches?

## What is measured

The 15 training scenes of the Middlebury Stereo Evaluation v3 at quarter size,
against its ground truth disparity, with the detector defaults and the matcher
defaults. The data is not part of the repository (see
[LICENSES.md](../LICENSES.md); D. Scharstein et al., "High-resolution
stereo datasets with subpixel-accurate ground truth", GCPR 2014).

- A match is **correct** if the left line, moved by the disparity, lies within
  2 px of the right line beside at least 30 % of its points.
- **Found** is the share of correct matches among the left lines of at least
  15 px for which such a right line of that length exists.
- The **depth error** of a 3D line is the median over its left line of the
  difference between its depth and the depth of the ground truth, relative to
  the latter.

The tool is
[`stereo_lines_report.py`](../../evaluation/python/tools/stereo_lines_report.py). Times are per
scene for matching and 3D lines together, without detection, from an optimized
build (`-c opt`) on 4 cores.

## Results

Detector `LsdCC`:

| Matcher | Matches | Correct | Found | 3D lines | Depth error, median | Within 2 % | Seconds |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `lbd` | 394 | 84 % | 69 % | 292 | 0.63 % | 78 % | 0.10 |
| `pairwise` | 331 | 89 % | 61 % | 245 | 0.59 % | 82 % | 0.08 |
| `graph` | 490 | 82 % | 83 % | 372 | 0.67 % | 75 % | 0.08 |
| `stereo` | 412 | 91 % | 77 % | 320 | 0.60 % | 80 % | 0.06 |

Detector `LsdEL`:

| Matcher | Matches | Correct | Found | 3D lines | Depth error, median | Within 2 % | Seconds |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `lbd` | 430 | 81 % | 66 % | 322 | 0.73 % | 75 % | 0.11 |
| `pairwise` | 347 | 88 % | 58 % | 262 | 0.66 % | 80 % | 0.09 |
| `graph` | 554 | 76 % | 79 % | 425 | 0.83 % | 69 % | 0.10 |
| `stereo` | 445 | 87 % | 73 % | 356 | 0.71 % | 76 % | 0.07 |

## Reading

`stereo` is the most often correct on these rectified pairs, `graph` finds the
most lines, `pairwise` is correct more often than `lbd` and finds fewer.

**The defaults were chosen on these same scenes**, so the numbers are a little
optimistic for other data. No held-out stereo set was measured.

### The defaults

Varied one at a time with `LsdCC`, before the final defaults were set; correct
and found:

| Matcher and value | Correct | Found |
| --- | ---: | ---: |
| `lbd`, `ratio` 1 | 82 % | 70 % |
| `lbd`, `ratio` 0.95 (chosen) | 84 % | 69 % |
| `lbd`, `ratio` 0.85 | 89 % | 65 % |
| `lbd`, without `rotation` | 81 % | 67 % |
| `stereo`, `max_distance` 0.6 (chosen) | 91 % | 77 % |
| `stereo`, `max_distance` 0.4 | 94 % | 73 % |

`pairwise` with 5 candidates per line was no better than with 2 and took twice
as long, and with 20 it mostly went over the limit of 10,000 candidates.

The least angle to the epipolar line, `min_angle`, trades the number of 3D
lines against their error (`stereo` matcher, measured before the final matcher
defaults):

| `min_angle` | 3D lines | Depth error, median | Within 2 % |
| ---: | ---: | ---: | ---: |
| 0.5° | 399 | 0.82 % | 70 % |
| 2° | 376 | 0.74 % | 73 % |
| 5° (chosen) | 329 | 0.61 % | 79 % |
| 10° | 285 | 0.52 % | 83 % |
| 20° | 232 | 0.45 % | 86 % |

### The stereo helper of `lsfm`

`lsfm.reconstruction.reconstruct_lines_stereo` took a match's left line from
its position in the list of matches, which has no entry for a line without a
candidate. After the first such line, every match named another left line. On
the same 15 scenes, per scene:

| | Matches | Correct | 3D lines |
| --- | ---: | ---: | ---: |
| Before | 64 | 21 % | 22 |
| With the line taken from the match | 239 | 76 % | 186 |

The helper is fixed, and a test covers it.

## In the browser

The [page of a pair](../../python/lsfm_analyzer/README.md#in-the-browser),
timed in Chromium on 4 cores with optimized bindings (`--config=release`), from
a person's action until the page has drawn its answer: choosing both pictures
(read, sent and detected with `LsdCC`), **Match** with `stereo` and
**Reconstruct**. Each time is the median of three runs, with the server and the
browser on one machine.

| Scene | Lines, left and right | Matches | 3D lines | Load, s | Match, s | Reconstruct, s |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Motorcycle | 2598 and 2585 | 628 | 505 | 0.18 | 0.22 | 0.14 |
| Piano | 1637 and 1672 | 478 | 370 | 0.20 | 0.19 | 0.14 |
| Adirondack | 1664 and 1579 | 407 | 353 | 0.18 | 0.20 | 0.14 |

The script that drove the browser is not part of the repository.

## How to reproduce

```bash
./tools/scripts/setup_mdb_dataset.sh --resolution Q
# and unpack MiddEval3-GT0-Q.zip from the same place to a folder of its own
bazel run -c opt //evaluation/python:stereo_lines_report -- \
    --data $PWD/resources/datasets/MDB/MiddEval3-Q \
    --truth <that folder>/MiddEval3/trainingQ
```

Add `--detector LsdEL` for the second table.
