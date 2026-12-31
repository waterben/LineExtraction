---
question: Do the Hough detectors find more of a line since they search across it, does LsdEL with its test against chance keep more lines since the fix, and what does keeping the second strong neighbor of an edge change?
answer: LsdHough detects 38 % of the marked length of the York Urban photos instead of 18 %, with a higher precision. LsdEL with the test keeps 1 % more segments, and its scores stay as they were. The second neighbor changes the segments of LsdEL by 0.02 % and no score that matters.
measured: 2026-12-31
machine: any
data: The 102 York Urban photos with every line marked (Cho, Yuille and Lee)
program: evaluation/changes/src/detector_length_eval.cpp
---
# Detector Fixes Report

Three fixes changed which segments detectors find.

- `LsdHough` and `LsdLd` searched for edges along a line. They search across it
  now ([89](https://github.com/waterben/LineExtraction/pull/89)). Before that,
  [83](https://github.com/waterben/LineExtraction/pull/83) made the Hough detectors
  keep edges they lost.
- `LsdEL` with `EL_USE_NFA` tests a segment against chance and splits it at a break.
  The split dropped the part in front of the break
  ([133](https://github.com/waterben/LineExtraction/pull/133)).
- Where an edge turned to one side, edge linking and patterns meant to keep a strong
  pixel on the other side as a new start. On one of the two sides they never did.
  [The second strong neighbor](#the-second-strong-neighbor) has the values.

Every detector runs with its defaults on each photo, and `CoverageMeasure` compares the
segments with the marked lines by the length they share. **Precision** is the share of
the detected length that lies on a marked line, **recall** the share of the marked
length that is detected. The photos have far more edges than marked lines, so the
precision of every detector is low.

## Results

The Hough detectors, before both changes (`4b137214`), between them (`82841ad4`) and
now:

| Detector | State | Segments | Total length, px | Precision | Recall | F1 |
|---|---|---:|---:|---:|---:|---:|
| `LsdHough` | before 83 | 147,600 | 5,389,785 | 0.094 | 0.195 | 0.127 |
| | before 89 | 157,334 | 5,851,164 | 0.080 | 0.183 | 0.111 |
| | now | 151,203 | 8,651,103 | 0.119 | 0.379 | 0.181 |
| `LsdHough`, direction map | before 83 | 133,175 | 4,447,185 | 0.110 | 0.191 | 0.140 |
| | before 89 | 142,645 | 4,832,994 | 0.093 | 0.178 | 0.122 |
| | now | 173,937 | 7,143,397 | 0.150 | 0.404 | 0.218 |
| `LsdHoughP` | before 83 | 291,393 | 5,843,075 | 0.130 | 0.296 | 0.181 |
| | before 89 | 304,500 | 6,085,296 | 0.122 | 0.290 | 0.172 |
| | now | 304,500 | 6,085,296 | 0.122 | 0.290 | 0.172 |

"Direction map" is `LsdHough` with `LD_TRACER_DIRMAP`. `LsdHoughP` uses OpenCV's
probabilistic Hough transform, which the second change did not touch.

`LsdEL` with its test against chance, before the fix (`3a2876d2`), after it
(`56d76d10`) and now:

| State | Segments | Total length, px | Precision | Recall | F1 |
|---|---:|---:|---:|---:|---:|
| before 133 | 294,024 | 4,440,752 | 0.461 | 0.780 | 0.580 |
| after 133 | 297,370 | 4,473,771 | 0.459 | 0.781 | 0.579 |
| now | 297,370 | 4,473,771 | 0.459 | 0.781 | 0.579 |

## The second strong neighbor

`LsdEL` with its defaults on the same photos, before (`c35ba982`) and after:

| Detector | State | Segments | Total length, px | Precision | Recall | F1 |
|---|---|---:|---:|---:|---:|---:|
| `LsdEL` | before | 448,888 | 5,554,749 | 0.389 | 0.809 | 0.525 |
| | after | 448,998 | 5,555,639 | 0.389 | 0.809 | 0.525 |
| `LsdEL` with the test against chance | before | 297,370 | 4,473,771 | 0.459 | 0.781 | 0.579 |
| | after | 297,425 | 4,474,283 | 0.459 | 0.781 | 0.578 |

With the [shipped presets](detector-scores.md#presets), the F1 of `LsdEL`, `LsdEP` and
the 15 variants of `LsdEL` on the 51 test photos moves by 0.001 at most, and the lines
per photo by 1 % at most. A new search of their presets on the training photos gave the
same parameters for 16 of the 17 detectors. For `LsdEL SQLGF Even` it gave others, which
score no better on the test photos (F1 of "balanced" 0.554 against 0.561), so the
presets stay as they were.

The walkers pick the next pixel by its direction first. They compare magnitudes only
where no neighbor has a fitting one, which is why the lines change so little.
`EsdDrawing`, which compares magnitudes at every step, takes part in no line detector
and was not measured here;
[its test](../../libs/edge/tests/test_edge_second_neighbor.cpp) shows the change.

## Reading

- The gain of `LsdHough` comes from searching across the line (89): it finds twice the
  marked length, and more of what it finds is marked.
- The two changes of 83 alone did not find more of the marked lines.
- The fix of `LsdEL` gives back lines, 1 % more segments, and changes no score that
  matters.

## How to reproduce

`./tools/scripts/setup_york_urban_lines.sh` downloads the photos and their marked lines.
The data has no license of its own; the script says what to cite.

```bash
truth=$PWD/resources/datasets/ground_truth/york_urban_lines_gt.csv
photos=$PWD/resources/datasets/YorkUrban/images
bazel run -c opt //evaluation/changes:detector_length_eval -- --truth $truth $photos
```

For a value before a change, the same program runs against the library of that commit,
with the two headers of the measure from this checkout. Put the commit in place of
`82841ad4`:

```bash
./tools/scripts/benchmark_at_commit.sh \
    --overlay evaluation/changes \
    --overlay libs/algorithm/include/algorithm/accuracy_measure.hpp \
    --overlay libs/algorithm/include/algorithm/ground_truth.hpp \
    82841ad4 //evaluation/changes:detector_length_eval -- --truth $truth $photos
```

The values of the second strong neighbor come from the same program, at the commit
before the fix, and from the preset tools of the
[detector scores](detector-scores.md#how-to-reproduce), which also search the presets:

```bash
./tools/scripts/benchmark_at_commit.sh --overlay evaluation/changes \
    c35ba982 //evaluation/changes:detector_length_eval -- --truth $truth $photos
D=$PWD/resources/datasets
git show c35ba982:resources/presets/lsd_presets.json > /tmp/presets.json
york="--ground-truth $D/ground_truth/york_urban_lines_test_gt.csv --image-dir $photos --measure coverage"
bazel run -c opt //evaluation/python:optimize_presets -- $york --jobs 4 --score /tmp/presets.json
./tools/scripts/benchmark_at_commit.sh --no-overlay c35ba982 \
    //evaluation/python:optimize_presets -- $york --jobs 4 --score /tmp/presets.json
```
