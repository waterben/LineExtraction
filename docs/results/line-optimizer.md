---
question: Which solver refines a line best, and how fast is it without dlib?
answer: LBFGS++, the default, takes 119 µs per line and ends 0.001 px from the true line, as cppoptlib's BFGS and L-BFGS-B do. Its conjugate gradient is 9 times slower.
measured: 2026-12-30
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

| Solver | Time per line | Error | When it replaced dlib |
|---|---:|---:|---:|
| LBFGS++ L-BFGS-B (default) | 119 µs | 0.001 px | 96 µs, 0.041 px |
| cppoptlib BFGS | 123 µs | 0.002 px | 99 µs, 0.032 px |
| cppoptlib L-BFGS-B | 122 µs | 0.001 px | 124 µs, 0.049 px |
| cppoptlib CG | 1,142 µs | 0.001 px | 897 µs, 0.028 px |
| dlib BFGS, the former default | removed | removed | 100 µs, 0.077 px |
| dlib L-BFGS | removed | removed | 95 µs, 0.078 px |
| dlib CG | removed | removed | 336 µs, 0.069 px |

The last column is the same scene measured against the library at the time:
`ee314eda`, where [53](https://github.com/waterben/LineExtraction/pull/53) replaced
dlib, and for dlib `c696365f`, the commit before it.

## Reading

- The default is as accurate as any solver built in.
- The errors of the last column are not the present ones. The accuracy improved with
  [113](https://github.com/waterben/LineExtraction/pull/113), which keeps line sampling
  inside the image, and the time grew by about 30 %.
- A real gradient image has more than one ridge. This test says what a solver does with
  a clean one. The [refinement report](line-refinement.md) measures the gain on detected
  lines.

## How to reproduce

```bash
bazel run -c opt //evaluation/changes:line_optimizer_eval
./tools/scripts/benchmark_at_commit.sh ee314eda //evaluation/changes:line_optimizer_eval
./tools/scripts/benchmark_at_commit.sh \
    --overlay evaluation/changes \
    --overlay evaluation/changes/old/line_optimizer_dlib.BUILD:evaluation/changes/BUILD.bazel \
    c696365f //evaluation/changes:line_optimizer_eval
```

The program has all solvers built in (`LSFM_LINE_OPTIMIZER_CPPOPTLIB`). The dlib
solvers have a program of their own, `evaluation/changes/old/line_optimizer_dlib.cpp`,
on the same scene.
