---
question: Which solver refines a line best, and how fast is it without dlib?
answer: LBFGS++, the default, takes 140 µs per line and ends 0.001 px from the true line, as cppoptlib's BFGS and L-BFGS-B do. Its conjugate gradient is 9 times slower.
measured: 2026-12-28
machine: 4 cores of an Intel Xeon at 2.1 GHz, built with -c opt, one thread
data: 2,000 random starts around a segment on a synthetic ridge image
program: evaluation/changes/src/line_optimizer_eval.cpp
---
# Line Optimizer Report

The image is a Gaussian ridge of 1 px along a known segment, as a gradient magnitude
along an edge looks. Each of 2,000 starts is the segment shifted across by up to
0.8 px and turned by up to 0.8°. The optimizer moves it back with its default stop
rule. The error is the mean distance of the two end points to the true line.

## Results

| Solver | Time per line | Error | Published in PR 53 |
|---|---:|---:|---:|
| LBFGS++ L-BFGS-B (default) | 140 µs | 0.001 px | 81 µs, 0.055 px |
| cppoptlib BFGS | 142 µs | 0.002 px | 121 µs, 0.041 px |
| cppoptlib L-BFGS-B | 142 µs | 0.001 px | 162 µs, 0.070 px |
| cppoptlib CG | 1,322 µs | 0.001 px | 886 µs, 0.035 px |
| dlib BFGS, the former default | removed | removed | 74 µs, 0.108 px |

The last column is from the pull requests that replaced dlib
([52](https://github.com/waterben/LineExtraction/pull/52),
[53](https://github.com/waterben/LineExtraction/pull/53)) and was not measured again,
since dlib is gone. PR 52 also gives dlib's L-BFGS with 77 µs and 0.113 px.

## Reading

- The default is as accurate as any solver built in.
- The errors of the last column are not the present ones: the same program built at
  that time gives 0.028 to 0.049 px. The accuracy improved with
  [113](https://github.com/waterben/LineExtraction/pull/113), which keeps line sampling
  inside the image, and the time grew by about 30 %.
- A real gradient image has more than one ridge. This test says what a solver does with
  a clean one, not how much [refinement](../concepts/line-refinement.md) gains on
  detected lines.

## How to reproduce

```bash
bazel run -c opt //evaluation/changes:line_optimizer_eval
```

The program has all solvers built in (`LSFM_LINE_OPTIMIZER_CPPOPTLIB`).
