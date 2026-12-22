# Tasks

## 1. WP-001 Find the zero crossings the Laplacian holds

Depends: none
Touches: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`, `docs/internal/backlog.md`

- [x] 1.1 Find a crossing over a single zero column as over a single zero row
  - Test: `libs/edge/tests/test_zc.cpp::ZCTest.SingleZeroCountsInBothDirections` -- fails today because `zc_base` tests the pixel to the right twice, so a minus, zero, plus step across columns has no seeds while its transposed image has them; also `ZCTest.TwoZerosAreNoCrossing`, which holds what the check is there for, in both directions
  - Change: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/edge/...`
  - Outcome: `bazel test //libs/edge/...`, 9 of 9 test targets pass (`test_zc` 13 of 13 tests after the review), and with `--config=clang` too. With the header of `HEAD` restored, `bazel test //libs/edge:test_zc --test_timeout=60` fails `SingleZeroCountsInBothDirections` for the minus to plus step across columns, with scalar and with matrix thresholds (no seeds where 4 are expected), and passes `TwoZerosAreNoCrossing`. The tests assert the seeds, the direction on the zero pixel and the transposed map and seeds of both steps, and no seeds and a map of -1 for two zeros. A temporary test, removed afterwards, found 4 seeds for minus, zero, minus along rows and along columns, which the backlog now records.
- [x] 1.2 Keep the zero crossings inside the image for every border
  - Test: `libs/edge/tests/test_zc.cpp::ZCTest.BorderBelowTheNeighborsActsAsTheSmallest` and `ZCTest.BorderCoveringTheImageFindsNothing` -- fail today because a border of 0 reads before the first row and one covering the image throws or runs past the last row; both cover `FastZC` and `PreciseZC` in every `process` and `processN` overload, the ones without a gradient included
  - Change: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/edge/...`, `bazel test --per_file_copt=libs/edge/tests/.*@-fsanitize=address --linkopt=-fsanitize=address //libs/edge:test_zc` (AddressSanitizer over the header code alone, so OpenCV is not rebuilt)
  - Outcome: `bazel test //libs/edge/...`, 9 of 9 test targets pass. `bazel test '--per_file_copt=libs/edge/tests/.*@-fsanitize=address' --linkopt=-fsanitize=address //libs/edge:test_zc` passes. With the header of `HEAD` restored, `BorderBelowTheNeighborsActsAsTheSmallest` fails for `FastZC` (other maps and seeds for a border of 0 in all eight calls, an OpenCV range assertion for a negative one) and `BorderCoveringTheImageFindsNothing` ends in a segmentation fault; temporary per-class tests, removed afterwards, showed that `PreciseZC` fails the first only in its two calls without a gradient, linear and cubic, and fails the second on its own (an OpenCV assertion when linear, an abort when cubic). The tests assert that a border of 0, -3 or `INT_MIN` gives the map and seeds of border 1, and that a covering border or a too small image gives a map of -1 and no seeds, in all eight `process` and `processN` calls of `FastZC` and of `PreciseZC` with linear and cubic interpolation. A temporary comparison of hashes on a random 17 x 19 Laplacian without zeros gave the same maps and seeds before and after for borders 1, 2, 3, 5 and 8 with a gradient and 2, 3, 5 and 8 without one; at a border of 1 without a gradient the second to last row and column are no longer searched, which `ZCTest.WithoutGradientTheSmallestBorderIsWiderBelowAndRight` holds (it fails with an end border of 1). Outside the planned paths, `tools/cpp/doc-comments-baseline.txt` loses the line `zc_base has no /// comment`, which the doc check reported as stale: `python3 -m tools.cpp.doc_comments libs/edge/include/edge/zc.hpp` then passes with no new finding (the run over every header did not finish within 550 s and was not completed).
- [x] 1.3 Compare a normalized gradient with the neighbor it points to
  - Test: `libs/edge/tests/test_zc.cpp::ZCTest.NormalizedGradientFindsTheSameCrossings` -- fails today because `FastZC::processN` rounds `ys * cols` and so reads another column for a tilted gradient, while `FastZC::process` on the same gradient finds every crossing
  - Change: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`
  - Validate: `bazel test //libs/edge/...`
  - Outcome: `bazel test //libs/edge/...`, 9 of 9 test targets pass. With the header of `HEAD` restored, `NormalizedGradientFindsTheSameCrossings` fails at 12 of its 16 angles, all but 0, 90, 180 and 270 degrees. The test asserts that `FastZC::processN` gives the seeds and the map of `FastZC::process` on the same unit gradients, and that there are seeds, with scalar and with matrix thresholds. clang-format 21.1.6 `--dry-run --Werror` on the two C++ files and `python3 -m tools.cpp.clang_tidy --files libs/edge/tests/test_zc.cpp` are clean.

## 2. WP-002 Compute gradients and suppressions without overflow

Depends: WP-001
Touches: `libs/imgproc/include/imgproc/magnitude.hpp`, `libs/imgproc/tests/test_magnitude.cpp`, `libs/imgproc/tests/test_gradient.cpp`, `libs/edge/include/edge/nms.hpp`, `libs/edge/tests/test_nms.cpp`, `libs/lsd/include/lsd/lsd_cc_base.hpp`, `libs/lsd/include/lsd/lsd_fbw.hpp`, `libs/lsd/include/lsd/lsd_burns.hpp`, `libs/lsd/tests/test_lsd_implementations.cpp`, `docs/internal/backlog.md`

- [ ] 2.1 Compute an integer magnitude inside its memory
  - Test: `libs/imgproc/tests/test_magnitude.cpp::MagnitudeTest.L2MatInteger` and `libs/imgproc/tests/test_gradient.cpp::GradientTest.DefaultMagnitudeIsTheIntegerNorm` -- fail today because `cv::sqrt` takes the `int` image for a `double` one
  - Change: `libs/imgproc/include/imgproc/magnitude.hpp`, `libs/imgproc/tests/test_magnitude.cpp`, `libs/imgproc/tests/test_gradient.cpp`
  - Validate: `bazel test //libs/imgproc/...`
- [ ] 2.2 Keep the squared magnitude of two saturated responses positive
  - Test: `libs/imgproc/tests/test_magnitude.cpp::MagnitudeTest.QuadraticSaturates` -- fails today because the square sum of two responses of -32768 is one more than `int` holds
  - Change: `libs/imgproc/include/imgproc/magnitude.hpp`, `libs/imgproc/tests/test_magnitude.cpp`
  - Validate: `bazel test //libs/imgproc/...`
- [ ] 2.3 Suppress strong responses along their own direction
  - Test: `libs/edge/tests/test_nms.cpp::NMSTest.StrongResponsesKeepTheirDirection` -- fails today because `axs * 65536` plus the 22.5 degree line overflows `int` above 27145, so a diagonal gradient counts as a vertical one; covers `FastNMS8` and `FastNMS4` with scalar and with matrix thresholds, and compares with the directions a `double` magnitude gives
  - Change: `libs/edge/include/edge/nms.hpp`, `libs/edge/tests/test_nms.cpp`
  - Validate: `bazel test //libs/edge/...`
- [ ] 2.4 Detect a strong diagonal edge behind a 7-tap Sobel as one segment
  - Test: `libs/lsd/tests/test_lsd_implementations.cpp::LSDTest.StrongDiagonalEdgeWithLargeKernel` -- fails today because `LsdCC` holds its own copy of the overflowing comparison and finds pieces or nothing; also runs `LsdFBW` and `LsdBurns` with their suppression, which hold the other two copies
  - Change: `libs/lsd/include/lsd/lsd_cc_base.hpp`, `libs/lsd/include/lsd/lsd_fbw.hpp`, `libs/lsd/include/lsd/lsd_burns.hpp`, `libs/lsd/tests/test_lsd_implementations.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/lsd/...`
