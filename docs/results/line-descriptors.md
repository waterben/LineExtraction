---
question: Does the library's LBD descriptor match lines better than the one of OpenCV, and with which bands?
answer: 79 % of its 30 best matches are right against 68 % with OpenCV's binary LBD, at 1.05 times the run time. 11 bands did 2 points better than 9 in a sweep over 30 pairs, and no better on 245 other pairs. The left-right and the generic descriptors find less than half as many lines as LBD.
measured: 2026-12-28
machine: 4 cores of an Intel Xeon at 2.1 GHz, built with -c opt
data: HPatches, 50 pairs of ten sequences of buildings, and 245 pairs of the 49 other viewpoint sequences
program: evaluation/python/tools/lbd_benchmark.py
---
# LBD Descriptor Benchmark

The data are ten sequences of buildings from HPatches, five pairs each from an easy
to a hard change of the viewpoint, which makes 50 pairs.

The benchmark was run again on 2026-12-28, after the fixes to the descriptor and to the
sampling of the image. Every accuracy of March 2026 came out the same. The parameter
sweep on the ten sequences is that of March.

## Configuration

| Parameter       | Value |
|-----------------|-------|
| `numBand`       | 9     |
| `widthBand`     | 7     |
| `maxDim`        | 800   |
| `minLen`        | 15    |
| `ratioThresh`   | 0.85  |
| `gtThreshold`   | 15.0  |
| `topK`          | 30    |
| Matching        | Cross-check + Lowe's ratio test |

## Results

### Overall Results

| Metric        | Our LBD (float, L2) | OpenCV LBD (binary, Hamming) |
|---------------|---------------------:|-----------------------------:|
| **Mean**      |           **79.2%**  |                       67.9%  |
| **Median**    |           **88.3%**  |                       70.0%  |

Our LBD outperforms OpenCV LBD by **+11.3 pp** mean accuracy.

### Per-Sequence Accuracy

| Sequence        | Our LBD | OpenCV LBD | Delta   |
|-----------------|--------:|-----------:|--------:|
| v_london        | 100.0%  |     92.0%  |  +8.0   |
| v_coffeehouse   |  93.3%  |     78.0%  | +15.3   |
| v_underground   |  70.7%  |     59.3%  | +11.4   |
| v_yard          |  82.0%  |     68.7%  | +13.3   |
| v_grace         |  69.3%  |     54.7%  | +14.6   |
| v_wall          |  98.7%  |     84.0%  | +14.7   |
| v_churchill     |  82.7%  |     70.0%  | +12.7   |
| v_gardens       |  80.0%  |     64.7%  | +15.3   |
| v_artisans      |  81.0%  |     66.7%  | +14.3   |
| v_wapping       |  34.0%  |     40.7%  |  −6.7   |

Our LBD wins on **9 / 10** sequences. The single loss (`v_wapping`) is the
hardest sequence with extreme perspective changes where both methods
struggle.

### Per-Difficulty Accuracy

Higher index = larger viewpoint change (harder).

| Difficulty | Our LBD | OpenCV LBD | Delta   |
|-----------:|--------:|-----------:|--------:|
|      idx=2 |  92.0%  |     91.3%  |  +0.7   |
|      idx=3 |  79.7%  |     65.3%  | +14.4   |
|      idx=4 |  84.0%  |     72.3%  | +11.7   |
|      idx=5 |  71.8%  |     55.3%  | +16.5   |
|      idx=6 |  68.3%  |     55.0%  | +13.3   |

Both methods perform comparably on easy pairs (idx=2). Our LBD's advantage
grows at harder difficulty levels, peaking at **+16.5 pp** at idx=5.

### Runtime Comparison

Average per-pair runtime (ms):

| Stage | Our LBD | OpenCV LBD | Ratio | Our LBD in March | OpenCV LBD in March |
|---|---:|---:|---:|---:|---:|
| Descriptor computation | 134.2 | 109.8 | 1.2x | 663.2 | 183.3 |
| Matching (fwd+bwd+knn) | 2,573.6 | 2,474.6 | 1.0x | 5,160.4 | 4,740.3 |
| **Total** | **2,707.8** | **2,584.4** | 1.05x | 5,823.6 | 4,923.6 |

Matching takes most of the time. The machine and the build of March are not recorded, so
the two dates cannot be compared.

### Parameter Sweep

Evaluated 6 `numBand × widthBand` configurations on idx 2–4 (30 pairs
each, 180 total evaluations).

| numBand | widthBand | Mean   | Median | n   | Time    |
|--------:|----------:|-------:|-------:|----:|--------:|
|       9 |         7 | 85.2%  | 91.7%  |  30 |  335.6s |
|       7 |         5 | 84.2%  | 90.0%  |  30 |  323.7s |
|       7 |         7 | 85.0%  | 91.7%  |  30 |  328.2s |
|       9 |         5 | 85.6%  | 95.0%  |  30 |  330.4s |
|       5 |         5 | 79.3%  | 86.7%  |  30 |  313.9s |
|      11 |         7 | **87.2%** | **93.3%** | 30 | 337.5s |

**Best configuration: `numBand=11, widthBand=7`** (mean 87.2%, +2.0 pp
over the default 9/7).

#### Observations

- More bands along the segment help: from 5 to 7 bands of 5 px by 4.9 pp, from 9 to
  11 bands of 7 px by 2.0 pp.
- The width matters less. With 7 bands, 7 px are 0.8 pp better than 5 px, with 9 bands
  0.4 pp worse.
- The smallest configuration (5/5) performs worst, losing 7.9 pp
  compared to the best.
- Runtime differences between configurations are negligible (~5%).

### The Sweep on Other Sequences

The bands were chosen on 30 of the pairs above. On the 49 other viewpoint sequences of
HPatches, five pairs each (idx 2 to 6):

| numBand | widthBand | Mean | Median |
|---:|---:|---:|---:|
| 9 | 7 | 73.3% | 86.7% |
| 11 | 7 | 73.3% | 90.0% |
| 13 | 7 | 72.8% | 86.7% |

The mean does not gain from more bands, so the default of 9 stays.

### Left-right and Generic Descriptors

`FdcGeneric` and `FdcGenericLR` with their three readers, beside `FdcLBD`, on the same
50 pairs (measured 2026-12-30, any machine). `LsdCC` detects the segments, two segments
that are each other's closest are a match, and a match is right if both show the same
line under the true homography (within 4 px and 8°). This rule is stricter than the one
of the tables above, and there is no ratio test, so the figures of LBD differ. `pos` is
the offset of the first band from the line.

| Descriptor | Matches | Right | Precision | 30 best right | Found of the findable |
|---|---:|---:|---:|---:|---:|
| LBD | 316 | 171 | 49.2 % | 78.0 % | 39.5 % |
| Generic, image | 362 | 6 | 1.7 % | 1.5 % | 1.4 % |
| Generic, gradient | 297 | 19 | 6.9 % | 5.0 % | 4.7 % |
| Generic, gradient and image | 277 | 27 | 9.6 % | 5.2 % | 6.4 % |
| Left-right, image, pos -1 | 362 | 6 | 1.7 % | 1.5 % | 1.4 % |
| Left-right, gradient, pos -1 | 297 | 19 | 6.9 % | 5.0 % | 4.7 % |
| Left-right, gradient and image, pos -1 | 277 | 27 | 9.6 % | 5.2 % | 6.4 % |
| Left-right, image, pos 1 | 319 | 18 | 5.9 % | 3.9 % | 4.4 % |
| Left-right, gradient, pos 1 | 259 | 60 | 22.2 % | 15.9 % | 14.3 % |
| Left-right, gradient and image, pos 1 | 254 | 64 | 23.0 % | 12.1 % | 14.9 % |
| Left-right, image, pos 2 | 316 | 21 | 6.8 % | 5.1 % | 5.0 % |
| Left-right, gradient, pos 2 | 253 | 73 | 27.0 % | 21.5 % | 17.1 % |
| Left-right, gradient and image, pos 2 | 252 | 80 | 28.4 % | 18.1 % | 18.3 % |
| Left-right, image, pos 3 | 308 | 21 | 7.0 % | 5.1 % | 4.9 % |
| Left-right, gradient, pos 3 | 252 | 76 | 28.9 % | 23.0 % | 18.0 % |
| Left-right, gradient and image, pos 3 | 250 | 83 | 29.9 % | 21.6 % | 19.2 % |

- LBD finds 39.5 % of the lines that can be found. The best of the others finds 19.2 %.
- With an offset `pos` of -1, a left-right descriptor reads the same two rows of pixels
  for its left and its right half, and ranks the matches as the generic one does. This
  was the default of `FdcGenericLR` until 2026-12-30.
- With the default of 2 the halves lie on the two sides of the line: with the gradient and
  the image it finds 18.3 % instead of 6.4 %. An offset of 1 finds less, and 3 finds
  1 point more. The default is the one `createGenericLRFdc` already passed.
- The helper that reads the image alone tells few lines apart. With the gradient, a
  left-right descriptor with `pos` 2 finds about four times as many as a generic one.

The descriptors read three bands a few pixels wide, so they are no match for the 9 bands
of 7 px of LBD. Their cost was not measured.

## How to reproduce

HPatches must be downloaded first:

```bash
./tools/scripts/setup_hpatches.sh
```

```bash
# Full benchmark (default: all 10 sequences, idx 2-6, top-30)
bazel run //evaluation/python:lbd_benchmark

# Custom difficulty range
bazel run //evaluation/python:lbd_benchmark -- --idx-range 2 4

# With best parameter config
bazel run //evaluation/python:lbd_benchmark -- --num-band 11 --width-band 7

# Parameter sweep (default: 6 configs, idx 2-4)
bazel run //evaluation/python:lbd_param_sweep

# Custom sweep
bazel run //evaluation/python:lbd_param_sweep -- --params "11,7" "13,9" "9,5"

# On the sequences the choice was not made on
bazel run -c opt //evaluation/python:lbd_param_sweep -- --sequences other \
    --idx-range 2 6 --params "9,7" "11,7" "13,7"

# The left-right and the generic descriptors
bazel run -c opt //evaluation/python:descriptor_report
```

Source of the data: <https://github.com/hpatches/hpatches-dataset>
