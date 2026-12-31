---
question: What did writing the color morphological gradient new from its paper change?
answer: With rejected pairs it is up to 14 times as fast on a gray image and up to 3 times on a color one. Without rejection its magnitudes equal the old ones at every pixel compared, with rejection at 99.7 % of them or more.
measured: 2026-12-30
machine: 4 cores of an Intel Xeon at 2.1 GHz, built with -c opt, one thread
data: a 512 x 512 photo of BSDS500 (101085) for the times, it and three images of resources/ for the magnitudes
program: evaluation/changes/src/rcmg_eval.cpp
---
# Color Morphological Gradient Report

`RCMGradient` was written new from the paper of Evans and Liu
([124](https://github.com/waterben/LineExtraction/pull/124)). This compares it with the
version before, at commit `4e626d48`, which was tagged `contrib`. A window of `m x m`
pixels may reject `s` pairs of the most different colors.

## Results

Median time of 5 runs:

| Window, rejected | Gray before | now | Color before | now |
|---|---:|---:|---:|---:|
| 3 x 3, 1 | 60 ms | 22 ms | 88 ms | 33 ms |
| 5 x 5, 3 | 577 ms | 60 ms | 909 ms | 269 ms |
| 7 x 7, 4 | 1,497 ms | 106 ms | 2,303 ms | 1,365 ms |

Times move by a fifth and more between two runs.

Equal magnitudes at window 3 with 0, 1 and 2 rejected, window 5 with 0 and 3, and
window 7 with 0 and 4, without the pixels closer to the border than half the window:

| Image, gray and color | Without rejection | With rejection |
|---|---:|---:|
| `101085.jpg`, gray | 100 % | 100 % |
| `101085.jpg`, color | 100 % | 99.73 % to 99.95 % |
| `resources/windmill.jpg`, `office.png` and `synthetic_challenge.png` | 100 % | 100 % |

The comparison also leaves out the last row above the lower border: the version before
left it at zero.

## Reading

- The rewrite is faster in every setting and gives practically the same result.
- A large window with color is still slow. `ColorSobelDerivative` takes about 20 ms
  per photo of York Urban for a whole detection ([report](color-gradient.md)).

## How to reproduce

```bash
bazel run -c opt //evaluation/changes:rcmg_eval
```

It times the gradient on the photo, which Bazel fetches. For the values before, and the
equal magnitudes, the same program runs against the old library, where `RCMGradient`
belonged to the contrib part, and writes its magnitudes into a folder:

```bash
mkdir -p /tmp/rcmg/before /tmp/rcmg/now
./tools/scripts/benchmark_at_commit.sh \
    --overlay evaluation/changes/src/rcmg_eval.cpp \
    --overlay evaluation/changes/src/bsds500.hpp \
    --overlay evaluation/changes/old/rcmg.BUILD:evaluation/changes/BUILD.bazel \
    4e626d48 //evaluation/changes:rcmg_eval -- - /tmp/rcmg/before
bazel run -c opt //evaluation/changes:rcmg_eval -- - /tmp/rcmg/now /tmp/rcmg/before
```

The photo is `-`; give the absolute path of another image in its place to compare that.
