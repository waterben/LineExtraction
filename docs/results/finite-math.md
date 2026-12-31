---
question: Which loops does the release build leave scalar because it keeps NaN and infinity, and what does that cost?
answer: Of the library's min and max loops, none measured gains from finite math. The loops that call atan2, sin or cos do, atan2 about 18 times, but no detector runs them by default.
measured: 2026-12-30
machine: 4 cores of an Intel Xeon at 2.1 GHz, one thread, GCC 13.3, built with --config=release
data: Random gradients of 1024 x 1024, 1000 random segments, and BSDS500 image 101085 scaled to 512 x 512
program: evaluation/changes/src/finite_math_eval.cpp
---
# Loops That Need Finite Math

`--config=release` keeps NaN and infinity working with `-fno-finite-math-only`
([build modes](../BAZEL.md#build-modes)). With that flag GCC leaves some loops scalar.
`find_finite_math_loops.sh` builds the libraries twice, with and without it, and lists
the loops of `libs/` that GCC vectorizes only with finite math. Those that run on many
values were then timed both ways.

## Results

The loops the script lists, apart from those of tests:

| Where | What the loop does | Timed by |
|---|---|---|
| `imgproc/polar.hpp` | `atan2`, `sin` and `cos` of every pixel | `finite_math_eval` |
| `imgproc/direction.hpp` | `atan2` of every pixel | as `Polar::phase` |
| `utility/matlab_helpers.hpp` | `acos` and `cos` of every pixel | not timed, the same kind |
| `imgproc/morphological_gradient.hpp` | lowest and highest value in the mask, gray images | `rcmg_eval` |
| `lfd/LineGraphMatcher.hpp` | best candidate of each neighbor, a few values each | `finite_math_eval` |
| `imgproc/gradient_arrows.hpp` | sums of `cos` and `sin` for the direction display | not timed, drawing |
| `imgproc/laplace.hpp`, `quadratureG2.hpp`, `quadratureSF.hpp`, `lfd/FeatureDescriptorLBD.hpp` | a filter kernel or weights, computed once | not timed |
| `edge/nfa.hpp` | seven terms of a series | not timed |

Times in ms, the fastest of seven alternating runs:

| Loop | Release | With finite math |
|---|---:|---:|
| `Polar::phase` (`atan2`) | 29.27 | 1.62 |
| `Polar::cart2Polar` (`sqrt`, `atan2`) | 28.86 | 1.91 |
| `Polar::polar2Cart` (`cos`, `sin`) | 11.96 | 2.28 |
| Line graph match, 1000 segments | 91.8 | 90.7 |

The color morphological gradient, the fastest of nine alternating runs:

| Mask, pixels left out | Gray, release | Gray, finite math | Color, release | Color, finite math |
|---|---:|---:|---:|---:|
| 3 x 3, 0 | 12.2 | 12.4 | 22.8 | 23.0 |
| 3 x 3, 1 | 23.5 | 24.7 | 43.4 | 40.7 |
| 3 x 3, 2 | 35.2 | 35.1 | 59.6 | 55.9 |
| 5 x 5, 0 | 22.1 | 22.3 | 91.2 | 99.7 |
| 5 x 5, 3 | 90.0 | 88.4 | 311.1 | 359.0 |
| 7 x 7, 0 | 33.3 | 32.9 | 270.8 | 339.7 |
| 7 x 7, 4 | 166.9 | 164.4 | 1270.4 | 1621.4 |

## Reading

- The min and max loops need no rewrite. The gray gradient and the line graph matcher take
  the same time within 5 %, and the color gradient is not faster with finite math.
- The math calls are another matter. GCC replaces them by the vector forms of glibc's
  libmvec only under `-ffast-math` as a whole, so `-fno-finite-math-only` costs a
  factor of 5 to 18 in these loops.
- libmvec is less exact than the scalar calls, by up to a few units in the last place,
  so vectorizing them in the release build would change results in the last digits.
- The times are of one machine with GCC 13.3. Other compilers may differ.

## How to reproduce

```bash
./tools/scripts/find_finite_math_loops.sh

bazel run --config=release //evaluation/changes:finite_math_eval
bazel run --config=release '--per_file_copt=^//.*@-ffinite-math-only' \
  //evaluation/changes:finite_math_eval

# the same two builds of the gradient, on an image of BSDS500, which Bazel downloads
bazel run --config=release //evaluation/changes:rcmg_eval -- /path/to/101085.jpg
bazel run --config=release '--per_file_copt=^//.*@-ffinite-math-only' \
  //evaluation/changes:rcmg_eval -- /path/to/101085.jpg
```
