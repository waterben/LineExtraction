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
| `detector_length_eval` | Length and coverage of the lines of the Hough and EL detectors | [Detector fixes](../../docs/results/detector-fixes.md) |
| `edge_count_eval` | Edge pixels of zero crossings and of Sobel filters of several sizes | [Edge pixels](../../docs/results/edge-pixels.md) |
| `header_defects_eval` | Sub-pixel offsets from integer magnitudes, and two ways of denoising color photos | [Header defects](../../docs/results/header-defects.md) |

Run one with `bazel run -c opt //evaluation/changes:<target> -- <arguments>`.
`line_matching_eval` takes the photos of BSDS500, and `rcmg_eval` one of them, from what
Bazel fetched.

## Before a change

The programs use the public classes, so most of them build against an older commit of
the library too. `tools/scripts/benchmark_at_commit.sh` checks such a commit out into a
worktree of its own, copies this folder into it and runs one of them there:

```bash
./tools/scripts/benchmark_at_commit.sh 71cfe294 \
    //evaluation/changes:edge_count_eval -- $PWD/resources/office.png
```

Each report names the commits of its "before" values. Where the older library needs
other dependencies, or another program, [`old/`](old) has the `BUILD` file that goes
into the worktree, and the report's command puts it there.
