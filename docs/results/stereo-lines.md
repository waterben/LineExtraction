---
question: How well are the lines of a rectified pair matched, and how accurate are the 3D lines made of the matches?
answer: The stereo matcher gets 91 % of its matches right and finds 77 % of the findable lines, with a median depth error of 0.60 %. The defaults were chosen on the same scenes.
measured: 2026-12-31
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
| `lbd` | 395 | 85 % | 69 % | 294 | 0.62 % | 79 % | 0.10 |
| `pairwise` | 332 | 89 % | 61 % | 245 | 0.59 % | 82 % | 0.08 |
| `graph` | 490 | 82 % | 83 % | 372 | 0.67 % | 75 % | 0.08 |
| `stereo` | 412 | 91 % | 77 % | 320 | 0.60 % | 80 % | 0.06 |

Detector `LsdEL`:

| Matcher | Matches | Correct | Found | 3D lines | Depth error, median | Within 2 % | Seconds |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `lbd` | 432 | 81 % | 66 % | 325 | 0.73 % | 75 % | 0.11 |
| `pairwise` | 348 | 88 % | 58 % | 262 | 0.67 % | 80 % | 0.09 |
| `graph` | 554 | 76 % | 79 % | 425 | 0.83 % | 69 % | 0.10 |
| `stereo` | 445 | 87 % | 73 % | 356 | 0.71 % | 76 % | 0.07 |

## Reading

`stereo` is the most often correct on these rectified pairs, `graph` finds the
most lines, `pairwise` is correct more often than `lbd` and finds fewer.

**The defaults were chosen on these same scenes**, so the numbers are a little
optimistic for other data. No held-out stereo set was measured.

### The defaults

Matcher values changed one at a time, with `LsdCC` (`--table defaults`); `rotation`
of `lbd` is on by default:

| Matcher and value | Correct | Found |
| --- | ---: | ---: |
| `lbd`, `ratio` 1 | 82 % | 71 % |
| `lbd`, `ratio` 0.95 (default) | 85 % | 69 % |
| `lbd`, `ratio` 0.85 | 90 % | 66 % |
| `lbd`, without `rotation` | 84 % | 65 % |
| `stereo`, `max_distance` 0.6 (default) | 91 % | 77 % |
| `stereo`, `max_distance` 0.4 | 94 % | 73 % |
| `pairwise`, `neighbors` 2 (default) | 89 % | 61 % |
| `pairwise`, `neighbors` 5 | 88 % | 61 % |

With 20 candidates per line, `pairwise` goes over its limit of 10,000 candidates on
12 of the 15 scenes.

The least angle to the epipolar line, `min_angle`, trades the number of 3D
lines against their error (`stereo` matcher, `--table min-angle`):

| `min_angle` | 3D lines | Depth error, median | Within 2 % |
| ---: | ---: | ---: | ---: |
| 0.5° | 388 | 0.80 % | 71 % |
| 2° | 366 | 0.72 % | 74 % |
| 5° (default) | 320 | 0.60 % | 80 % |
| 10° | 277 | 0.51 % | 85 % |
| 20° | 224 | 0.43 % | 88 % |

### The stereo helper of `lsfm`

`lsfm.reconstruction.reconstruct_lines_stereo` took a match's left line from
its position in the list of matches, which has no entry for a line without a
candidate. After the first such line, every match named another left line. On
the same 15 scenes, per scene:

| | Matches | Correct | 3D lines |
| --- | ---: | ---: | ---: |
| Before | 64 | 21 % | 22 |
| With the line taken from the match | 239 | 76 % | 186 |

The helper is fixed, and a test covers it. The first row is `--table helper` against
the library at the commit before the fix, `24264d30`, with the parts the report needs
from this checkout:

```bash
./tools/scripts/benchmark_at_commit.sh \
    --overlay evaluation/python \
    --overlay python/lsfm_analyzer \
    --overlay python/lsfm/data.py \
    --overlay resources/BUILD.bazel \
    --overlay resources/synthetic_simple_gt.csv \
    --overlay resources/synthetic_challenge_gt.csv \
    24264d30 //evaluation/python:stereo_lines_report -- \
    --data $PWD/resources/datasets/MDB/MiddEval3-Q --table helper
```

The helper also took a `ratio_threshold` it did not apply. It applies it now, with its
default of 0.75, which drops matches that hardly differ from the second best
candidate. `--table helper` measures both rows:

| Ratio test | Matches | Correct | 3D lines |
| --- | ---: | ---: | ---: |
| off | 239 | 76 % | 186 |
| 0.75 (default) | 195 | 85 % | 158 |

It also keeps a match only if the two lines are each other's best candidate now
([cross check](reconstruction-benchmark.md#the-cross-check)), which `--table helper`
measures with the present rotation filter:

| Ratio test | Matches | Correct | 3D lines |
| --- | ---: | ---: | ---: |
| off | 187 | 92 % | 161 |
| 0.75 (default) | 170 | 94 % | 147 |

## In the browser

The [page of a pair](../../python/lsfm_analyzer/README.md#in-the-browser),
timed in Chromium with optimized bindings, from
a person's action until the page has drawn its answer: choosing both pictures
(read, sent and detected with `LsdCC`), **Match** with `stereo` and
**Reconstruct**. Each time is the median of three runs, with the server and the
browser on one machine, 4 cores of an Intel Xeon at 2.6 GHz (2026-12-29).

| Scene | Lines of both pictures | Matches | 3D lines | Load, s | Match, s | Reconstruct, s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Motorcycle | 5183 | 628 | 505 | 0.21 | 0.14 | 0.06 |
| Piano | 3309 | 478 | 370 | 0.18 | 0.10 | 0.06 |
| Adirondack | 3243 | 407 | 353 | 0.17 | 0.09 | 0.05 |

## How to reproduce

```bash
./tools/scripts/setup_mdb_dataset.sh --resolution Q
bazel run -c opt //evaluation/python:stereo_lines_report -- \
    --data $PWD/resources/datasets/MDB/MiddEval3-Q
```

Add `--detector LsdEL` for the second table, and `--table defaults`,
`--table min-angle` or `--table helper` for the others. The times in the browser come
from another tool:

```bash
python3 -m tools.ci.targets run "BAZEL_FLAGS=--compilation_mode=opt" bindings-env
PYTHONPATH=python uv run python -m evaluation.python.tools.page_timings --only pair \
    --scenes $PWD/resources/datasets/MDB/MiddEval3-Q
```
