---
question: Which loops does the release build leave scalar because it keeps NaN and infinity, and what does that cost?
answer: The loops that call atan2, sin or cos were 5 to 17 times as slow as they are now, with vector calls of their own, which changes 2 of 396,466 segments of the two phase congruency Laplacian detectors. None of the min and max loops measured gains from finite math.
measured: 2026-12-30
machine: 4 cores of an Intel Xeon at 2.1 GHz, one thread, GCC 13.3, built with --config=release
data: Random gradients of 1024 x 1024, 1000 random segments, the 102 images of York Urban, and BSDS500 image 101085 scaled to 512 x 512
program: evaluation/changes/src/finite_math_eval.cpp
---
# Loops That Need Finite Math

`--config=release` keeps NaN and infinity working with `-fno-finite-math-only`
([build modes](../BAZEL.md#build-modes)). With that flag GCC leaves some loops scalar.
`find_finite_math_loops.sh` builds the libraries twice, with and without it, and lists
the loops of `libs/` that GCC vectorizes only with finite math.

## Results

### The math calls

The vector forms of `atan2`, `sin`, `cos` and `acos` are in glibc's libmvec, and glibc
declares them only under `-ffast-math` as a whole.
[`utility/vector_math.hpp`](../../libs/utility/include/utility/vector_math.hpp) declares
them under names of its own, so `-fno-finite-math-only` stays. `Polar`, `Direction` and
the element-wise functions of `matlab_helpers.hpp` use these names. A build with
`LSFM_NO_VECTOR_MATH` defined has the standard calls, which is what the release build had
before.

Times in ms, the fastest of seven alternating runs. The two detectors are `LsdEL` with
the Laplacian of phase congruency as edge source (`Pclsq` and `Pclsqf`), which calls
`atan2` on every pixel, on the first ten images of York Urban:

| What | Standard calls | Vector calls |
|---|---:|---:|
| `Polar::phase` (`atan2`) | 27.85 | 1.60 |
| `Polar::cart2Polar` (`sqrt`, `atan2`) | 28.76 | 1.73 |
| `Polar::polar2Cart` (`cos`, `sin`) | 12.09 | 2.26 |
| `LsdEL` with `Pclsq`, ten images | 271 | 229 |
| `LsdEL` with `Pclsqf`, ten images | 632 | 573 |

### The min and max loops

The other loops the script lists, apart from those of tests:

| Where | What the loop does | Timed by |
|---|---|---|
| `imgproc/morphological_gradient.hpp` | lowest and highest value in the mask, gray images | `rcmg_eval` |
| `lfd/LineGraphMatcher.hpp` | best candidate of each neighbor, a few values each | `finite_math_eval` |
| `imgproc/gradient_arrows.hpp` | sums of `cos` and `sin` for the direction display | not timed, drawing |
| `imgproc/laplace.hpp`, `quadratureG2.hpp`, `quadratureSF.hpp`, `lfd/FeatureDescriptorLBD.hpp` | a filter kernel or weights, computed once | not timed |
| `edge/nfa.hpp` | seven terms of a series | not timed |

The line graph matcher takes 91.8 ms for 1000 segments, and 90.7 ms with finite math.
The color morphological gradient in ms, the fastest of nine alternating runs:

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

What changes in the results:

- NaN, infinity and signed zeros give what the standard calls give, in `float` and
  `double` (`test_vector_math`).
- Other values can differ by a few units in the last place. A vectorized loop also leaves
  the last values of a row to the standard calls, so a result can depend on its column.
- Of the 396,466 segments of `Pclsq` and `Pclsqf` on the 102 images of York Urban, one
  segment of one image is now split into two, and one segment of another image is gone.
- The default detectors do not call these functions. `LsdEL`, `LsdEP` and `LsdLd` do with
  their precise sub-pixel flag, and edge sources that are set to read directions do.
- Clang, other processors and glibc before 2.35 keep the standard calls.

The min and max loops need no rewrite. The gray gradient and the line graph matcher take
the same time within 5 %, and the color gradient is not faster with finite math. The
times are of one machine with GCC 13.3. Other compilers may differ.

## How to reproduce

```bash
./tools/scripts/find_finite_math_loops.sh

# the times: with the vector calls, with the standard ones, and with finite math
./tools/scripts/setup_york_urban_lines.sh
images="$(ls $PWD/resources/datasets/YorkUrban/images/*.jpg | head -10)"
bazel run --config=release //evaluation/changes:finite_math_eval -- $images
bazel run --config=release '--per_file_copt=^//.*@-DLSFM_NO_VECTOR_MATH' \
  //evaluation/changes:finite_math_eval -- $images
bazel run --config=release '--per_file_copt=^//.*@-ffinite-math-only' \
  //evaluation/changes:finite_math_eval -- $images

# the segments of both detectors on all images, to compare two builds with diff
images="$(ls $PWD/resources/datasets/YorkUrban/images/*.jpg)"
bazel run --config=release //evaluation/changes:finite_math_eval -- --segments $images >vector.txt
bazel run --config=release '--per_file_copt=^//.*@-DLSFM_NO_VECTOR_MATH' \
  //evaluation/changes:finite_math_eval -- --segments $images >standard.txt
diff standard.txt vector.txt

# the two builds of the gradient, on an image of BSDS500, which Bazel downloads
bazel run --config=release //evaluation/changes:rcmg_eval -- /path/to/101085.jpg
bazel run --config=release '--per_file_copt=^//.*@-ffinite-math-only' \
  //evaluation/changes:rcmg_eval -- /path/to/101085.jpg
```
