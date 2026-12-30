# What a Change Gained

Programs that measure one question each, so that the values before and after a change
can be compared. Their results are reports in [docs/results](../../docs/results/README.md),
which give the commands and the data.

| Target | Measures | Report |
|--------|----------|--------|
| `line_matching_eval` | Right matches of the pairwise, stereo and motion matchers and of the rotation filter | [Line matching](../../docs/results/line-matching.md) |
| `line_optimizer_eval` | Time and end-point error of each solver of the line optimizer | [Line optimizer](../../docs/results/line-optimizer.md) |
| `color_gradient_eval` | Scores of detectors on the gray and on the color image | [Color gradient](../../docs/results/color-gradient.md) |
| `rcmg_eval` | Run time and magnitudes of the color morphological gradient | [Color morphological gradient](../../docs/results/color-morphological-gradient.md) |
| `finite_math_eval` | Loops that call `atan2`, `sin` and `cos`, and others that GCC vectorizes only with finite math | [Finite math](../../docs/results/finite-math.md) |
| `edge_count_eval` | Edge pixels of zero crossings and of Sobel filters of several sizes | [Edge pixels](../../docs/results/edge-pixels.md) |

Run one with `bazel run -c opt //evaluation/changes:<target> -- <arguments>`; without
arguments a program that needs them prints its usage.

The programs use the public classes, so most of them build against an older commit of
the library too: copy this folder into a checkout of that commit.
