---
question: What did writing the color morphological gradient new from its paper change?
answer: With rejected pairs it is up to 10 times as fast. Without rejection its magnitudes equal the old ones at every pixel tested, with rejection at 99.9 % of them or more.
measured: 2026-12-28
machine: 4 cores of an Intel Xeon at 2.1 GHz, built with -c opt, one thread
data: a 512 x 512 photo of BSDS500 (101085) for the times, five images for the magnitudes
program: evaluation/changes/src/rcmg_eval.cpp
---
# Color Morphological Gradient Report

`RCMGradient` was written new from the paper of Evans and Liu
([124](https://github.com/waterben/LineExtraction/pull/124)). This compares it with the
version before, which was tagged `contrib`. A window of `m x m` pixels may reject `s`
pairs of the most different colors.

## Results

Median time of 5 runs:

| Window, rejected | Gray before | now | Color before | now |
|---|---:|---:|---:|---:|
| 3 x 3, 1 | 70 ms | 26 ms | 111 ms | 48 ms |
| 5 x 5, 3 | 620 ms | 91 to 104 ms | 975 ms | 370 ms |
| 7 x 7, 4 | 1,675 ms | 163 ms | 3,010 ms | 1,430 to 1,450 ms |

Equal magnitudes on five images (the photo, `resources/windmill.jpg`,
`resources/office.png`, a synthetic scene and noise), at window 3 with 0, 1 and 2
rejected, window 5 with 0 and 3, and window 7 with 0 and 4:

| Image | Without rejection | With rejection |
|---|---:|---:|
| gray | 100 % | 100 % |
| color | 100 % | 99.91 % to 99.99 % |

The pull request measured 67 → 26, 593 → 88 and 1,554 → 152 ms on gray and 78 → 41,
687 → 299 and 1,876 → 1,136 ms on color, and at least 98 % equal magnitudes.

## Reading

- The rewrite is faster in every setting and gives practically the same result.
- A large window with color is still slow. `ColorSobelDerivative` takes about 20 ms
  per photo of York Urban for a whole detection ([report](color-gradient.md)).

## How to reproduce

```bash
bazel run -c opt //evaluation/changes:rcmg_eval -- /path/to/BSDS500/data/images/val/101085.jpg
```

A second argument names a folder to write the magnitudes into. The values before are
those of the same calls against the old library, at the commit before the pull request.
