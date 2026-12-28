---
question: What does a parameter search gain over a detector's "balanced" preset, and how many parameter sets does it need?
answer: Its F1 is 0.03 to 0.08 higher when the number of lines does not matter, and not higher with at most 400 lines per photo. For six of seven detectors 200 sets come within 0.01 of the score of 500.
measured: 2026-12-28
machine: 4 cores of an Intel Xeon at 2.3 GHz, built with -c opt
data: York Urban with every line marked (51 photos to search on, 51 to score)
program: evaluation/python/tools/parameter_search_report.py
---
# Detector Comparison and Parameter Search Report

What does `lsfm_analyzer.search_parameters`
(see [the analyzer](../../python/lsfm_analyzer/README.md#parameter-search))
gain over a detector's "balanced" preset, and how many parameter sets does it
need? `lsfm_analyzer.compare` scores the results.

## What is measured

The seven MIT detectors of `le_lsd` that have presets, on the York Urban photos
with every line marked (`york_urban_lines` in
[resources/README.md](../../resources/README.md)). The scores are by shared
length, as [Detector Scores](detector-scores.md#what-the-scores-count) describes: 2 px and
10°, each the mean over the photos.

1. **Search** on the 51 photos of the training half: 500 random sets of the
   default search space (seed 42), ranked by F1. Values outside of the space
   are those of the "balanced" preset.
2. **Score** on the 51 photos of the test half, which took no part in the
   search:
   - *balanced preset*: the values the detector ships with,
   - *search*: the set with the best F1 on the training photos,
   - *search, up to 400 lines*: the best F1 among the sets with at most 400
     lines per training photo, the limit the "balanced" presets were chosen
     with.

The time per photo is the median over the photos of the shortest of three
detections, without the preprocessing. One optimized build (`-c opt`) on 4 cores
of an Intel Xeon at 2.3 GHz. Four searches ran side by side, one per core, so a
search alone may be faster than its time below.

## Results

### On the test photos

| Detector | Set | P | R | F1 | Lines per photo | ms per photo |
|:---------|:----|--:|--:|---:|----------------:|-------------:|
| LsdCC | balanced preset | 0.799 | 0.618 | 0.690 | 375 | 3.9 |
| LsdCC | search | 0.817 | 0.660 | 0.724 | 806 | 3.1 |
| LsdCC | search, up to 400 lines | 0.827 | 0.584 | 0.677 | 324 | 3.8 |
| LsdCP | balanced preset | 0.849 | 0.568 | 0.673 | 366 | 3.8 |
| LsdCP | search | 0.797 | 0.675 | 0.724 | 839 | 3.8 |
| LsdCP | search, up to 400 lines | 0.857 | 0.544 | 0.658 | 341 | 3.8 |
| LsdBurns | balanced preset | 0.787 | 0.602 | 0.675 | 361 | 9.0 |
| LsdBurns | search | 0.817 | 0.641 | 0.711 | 630 | 7.0 |
| LsdBurns | search, up to 400 lines | 0.773 | 0.580 | 0.655 | 355 | 6.4 |
| LsdFBW | balanced preset | 0.815 | 0.601 | 0.684 | 365 | 10.8 |
| LsdFBW | search | 0.748 | 0.712 | 0.723 | 784 | 11.3 |
| LsdFBW | search, up to 400 lines | 0.818 | 0.598 | 0.683 | 365 | 8.8 |
| LsdEL | balanced preset | 0.777 | 0.492 | 0.596 | 389 | 3.1 |
| LsdEL | search | 0.727 | 0.639 | 0.671 | 1452 | 2.9 |
| LsdEL | search, up to 400 lines | 0.731 | 0.506 | 0.591 | 381 | 4.4 |
| LsdEP | balanced preset | 0.780 | 0.508 | 0.608 | 388 | 3.4 |
| LsdEP | search | 0.725 | 0.640 | 0.672 | 861 | 2.7 |
| LsdEP | search, up to 400 lines | 0.791 | 0.485 | 0.594 | 352 | 3.2 |
| LsdHoughP | balanced preset | 0.584 | 0.350 | 0.414 | 339 | 18.1 |
| LsdHoughP | search | 0.516 | 0.434 | 0.449 | 717 | 17.6 |
| LsdHoughP | search, up to 400 lines | 0.493 | 0.373 | 0.398 | 243 | 21.5 |

The balanced rows give the same precision, recall, F1 and line counts as
[Detector Scores](detector-scores.md), which another tool computes. Its times are higher,
since it takes them differently and on another machine.

### Samples needed

The best F1 on the training photos after the first sets of the same search:

| Detector | 50 sets | 100 sets | 200 sets | 500 sets | Search s |
|:---------|-------:|-------:|-------:|-------:|-------:|
| LsdCC | 0.712 | 0.712 | 0.714 | 0.721 | 144 |
| LsdCP | 0.696 | 0.696 | 0.721 | 0.721 | 153 |
| LsdBurns | 0.715 | 0.715 | 0.719 | 0.719 | 199 |
| LsdFBW | 0.723 | 0.723 | 0.723 | 0.723 | 252 |
| LsdEL | 0.632 | 0.660 | 0.665 | 0.665 | 134 |
| LsdEP | 0.658 | 0.666 | 0.668 | 0.670 | 150 |
| LsdHoughP | 0.367 | 0.389 | 0.389 | 0.454 | 475 |

## Findings

1. **A search for the best F1 gains 0.03 to 0.08 in F1 over "balanced"**, mostly
   by returning more lines: 1.7 to 3.7 times as many. Recall rises for every
   detector. Precision falls for five of the seven and rises for `LsdCC` and
   `LsdBurns`.
2. **With at most 400 lines the search does not beat "balanced"**: its F1 is
   0.001 to 0.020 lower for every detector. The presets come from a longer
   search (500 random sets and 501 near the best of them), so they are the
   better start where the number of lines matters.
3. **It also beats the F1 of the "accurate" preset, with fewer lines.** *search*
   is 0.004 to 0.027 above the "accurate" F1 of those scores for all seven, with
   less than half as many lines for four of them. "accurate" was chosen for
   recall, not F1, so it finds more of the marked length.
4. **200 sets are within 0.01 of the 500-set score for six detectors.**
   `LsdHoughP`, with six searched values, still gains 0.065 after 200 sets. The
   default of `samples` is 100: raise it for a detector with a large space.
5. **Detection is not slower with the found sets.** The time of *search* is at
   most 5 % above that of "balanced", and often below it. What uses the lines
   afterwards has more of them to handle.

## How to reproduce

```bash
./tools/scripts/setup_york_urban_lines.sh
bazel run -c opt //evaluation/python:parameter_search_report -- --jobs 4 \
    --image-dir $PWD/resources/datasets/YorkUrban/images \
    --train $PWD/resources/datasets/ground_truth/york_urban_lines_train_gt.csv \
    --test $PWD/resources/datasets/ground_truth/york_urban_lines_test_gt.csv
```

The seed is fixed, so a second run tries the same sets. The times move between
runs and machines.

The line annotation is downloaded by the script and is not part of this
repository, since it states no license.
