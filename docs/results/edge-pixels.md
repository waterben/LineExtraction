---
question: What did the fixes of the zero crossings and of large Sobel kernels change in the edges found?
answer: On office.png the Laplacian finds 0.5 % fewer edge pixels, since a response that only touches zero is no crossing any more. A Sobel of 7 or 11 taps finds 39 % and 36 % fewer, because its response no longer saturates.
measured: 2026-12-28
machine: any
data: resources/office.png
program: evaluation/changes/src/edge_count_eval.cpp
---
# Edge Pixel Report

The edge pixels of zero crossings and of the non-maximum suppression after a Sobel of
several sizes, before and after
[105](https://github.com/waterben/LineExtraction/pull/105). The zero crossings take a
threshold of 0.008 of the range of each response, the suppression takes 0.004 and
0.012.

## Results

| Response | Before | Now |
|---|---:|---:|
| `LaplaceSimple<uchar, short>` | 32,868 | 32,714 |
| `LaplaceSimple<uchar, float>` | 32,868 | 32,714 |
| `LoG<uchar, float>` | 31,945 | 31,943 |
| Sobel, 3 taps | 52,935 | 52,935 |
| Sobel, 5 taps | 45,111 | 45,111 |
| Sobel, 7 taps | 64,464 | 39,341 |
| Sobel, 11 taps | 50,322 | 32,359 |

The pull request gives 64,558 → 39,503 for 7 taps, 45,915 for 5 and 32,590 for 11,
with the same sizes.

## Reading

- Detectors with a Sobel of 3 or 5 taps give what they gave.
- A Sobel of 7 taps or more, from 8-bit images to `short`, saturated from steps of 52
  gray values on, so every strong edge passed the upper threshold. Its thresholds now
  stand for the same share of the full contrast as with 3 and 5 taps.
- Fewer edge pixels say what changed, not that the edges are better: no ground truth is
  compared here.

## How to reproduce

```bash
bazel run -c opt //evaluation/changes:edge_count_eval -- $PWD/resources/office.png
```

The values before are those of the same program built at the commit before the pull
request, `71cfe294`:

```bash
./tools/scripts/benchmark_at_commit.sh 71cfe294 \
    //evaluation/changes:edge_count_eval -- $PWD/resources/office.png
```
