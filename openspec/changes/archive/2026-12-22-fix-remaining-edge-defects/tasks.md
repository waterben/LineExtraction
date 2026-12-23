# Tasks

## 1. WP-001 Report a zero crossing only where the sign changes

Depends: none
Touches: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`, `docs/internal/backlog.md`

- [x] 1.1 Find no crossing where the Laplacian only touches zero
  - Test: `libs/edge/tests/test_zc.cpp::ZCTest.TouchingZeroIsNoCrossing` -- fails today because `zc_base` accepts a zero whose neighbors have the same sign; covers rows and columns, both signs, scalar and matrix thresholds, `short` and `float`, for which a value below `eps_zero` of either sign counts as zero
  - Change: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/edge/...`
  - Outcome: `bazel test //libs/edge/...`, 10 of 10 test targets pass (`test_zc` 15 of 15 tests). With the header of `HEAD` restored, `bazel test //libs/edge:test_zc --test_timeout=60` fails `TouchingZeroIsNoCrossing` and passes the other 14 tests: minus, zero, minus and plus, zero, plus are found in `short` and in `float`, for a zero of +0, -0, +0.0005 and -0.0005 and for two small values of opposite sign, along rows and columns, with scalar and with matrix thresholds. The test asserts no seeds and a map of -1 for all of them. `SignChangeThroughASmallFloatCountsOnce`, which passes with either header, holds that a sign change through such a `float` value gives one seed per row on that pixel, its direction, and no other edge, rows and columns alike. clang-format `--dry-run --Werror` on the two C++ files, `uv run --no-sync python -m tools.cpp.doc_comments libs/edge/include/edge/zc.hpp` and `uv run --no-sync python -m tools.cpp.clang_tidy --files libs/edge/tests/test_zc.cpp` are clean.
- [x] 1.2 Find a crossing whose step exceeds the Laplacian's type
  - Test: `libs/edge/tests/test_zc.cpp::ZCTest.StepsBeyondShortCount` -- fails today because the difference of two `short` responses is stored in a `short` and wraps; covers `zc_base`, every overload of `FastZC` and the direction `zc_base` gives a diagonal step
  - Change: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/edge/...`
  - Outcome: `bazel test //libs/imgproc/... //libs/edge/... //libs/lsd/... //libs/algorithm/...`, 49 of 49 test targets pass (`test_zc` 16 of 16 tests). With the header of `HEAD` restored, `test_zc` does not build under the strict flags, because the overloads with threshold maps narrow the `int` step to `short`; with `--per_file_copt=libs/edge/tests/test_zc.cpp@-Wno-error`, `StepsBeyondShortCount` and `TouchingZeroIsNoCrossing` fail and the others pass. The test asserts the exact seeds, directions and edge count for steps of 60000 and 65535 in `short` and of 4000000000 in `int`, in all eight calls of `FastZC`, along rows and columns, and across a diagonal with `EZCMap8` and `EZCMap4`. `EZCMap4::mapDiff` compares signs instead of multiplying the two steps, whose product overflows. A temporary program gave for `resources/office.png` (640 x 428), default thresholds, before and after: `LaplaceSimple<uchar, short>` 12712 and 12681 seeds, 32868 and 32714 edge pixels; `LoG<uchar, float>` 13087 and 13085 seeds, 31945 and 31943 edge pixels. clang-format, `tools.cpp.doc_comments` on `zc.hpp` and `tools.cpp.clang_tidy --files libs/edge/tests/test_zc.cpp` are clean.

## 2. WP-002 Compute large Sobel gradients and absolute magnitudes in range

Depends: none
Touches: `libs/imgproc/include/imgproc/derivative.hpp`, `libs/imgproc/include/imgproc/derivative_gradient.hpp`, `libs/imgproc/include/imgproc/magnitude.hpp`, `libs/imgproc/tests/test_derivative.cpp`, `libs/imgproc/tests/test_gradient.cpp`, `libs/imgproc/tests/test_magnitude.cpp`, `libs/imgproc/README.md`, `libs/edge/tests/test_nms.cpp`, `libs/lsd/tests/test_lsd_implementations.cpp`, `docs/internal/backlog.md`

- [x] 2.1 Fill the absolute magnitude in its own type
  - Test: `libs/imgproc/tests/test_magnitude.cpp::MagnitudeTest.L1Mat` and `MagnitudeTest.L1MatHoldsTheLargestSum` -- fail today because the image is `CV_16S` and saturates at 32767; the first held that type and changes with the fix; also a submatrix, which the function accepts today
  - Change: `libs/imgproc/include/imgproc/magnitude.hpp`, `libs/imgproc/tests/test_magnitude.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/imgproc/...`
  - Outcome: `bazel test //libs/imgproc/... //libs/edge/... //libs/lsd/... //libs/algorithm/...`, 49 of 49 test targets pass. With the headers of `HEAD` restored and `--copt=-Wno-error`, `L1Mat` and `L1MatHoldsTheLargestSum` fail. The second asserts sums of 65536, 65535 and 32773 in `int` and in `float` and 32767 in `short`, for a part of a larger image, and the same sums where the output is one of the inputs.
- [x] 2.2 Keep the response of a large Sobel kernel inside its type
  - Test: `libs/imgproc/tests/test_derivative.cpp::DerivativeTest.LargeSobelDoesNotSaturate` and `libs/edge/tests/test_nms.cpp::NMSTest.LargeSobelKeepsDiagonalEdges` -- fail today because a step of 255 reaches 163200 with 7 taps; the first compares 7 to 31 taps with the filter in `double`, checks that `max()` is the response to a step, and that 3 and 5 taps give the integer responses; the second suppresses a strong edge every 15 degrees from the gradient and from its direction and finds it unbroken with both
  - Change: `libs/imgproc/include/imgproc/derivative.hpp`, `libs/imgproc/tests/test_derivative.cpp`, `libs/edge/tests/test_nms.cpp`, `libs/lsd/tests/test_lsd_implementations.cpp`, `libs/imgproc/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/imgproc/... //libs/edge/... //libs/lsd/... //libs/algorithm/...`
  - Outcome: `bazel test //libs/imgproc/... //libs/edge/... //libs/lsd/... //libs/algorithm/...`, 49 of 49 test targets pass. With the headers of `HEAD` restored, `LargeSobelDoesNotSaturate` and `LargeSobelKeepsDiagonalEdges` fail; `SobelScalesNoOtherType`, which holds the unscaled response of 640 for `float` and for 16-bit images, passes with both. A temporary program on `resources/office.png` (640 x 428), `QuadraticMagnitude<short, int>`, high threshold 0.012 and 0.05, a third of it as the low one: 3 and 5 taps give the same edge pixels and seeds before and after; 7 taps 64558 and 45640 edge pixels before, 39503 and 15014 after; 11 taps 52190 for either threshold before, 32590 and 13497 after. The two filters of the gradient take, with OpenCV 4.13 on one core, 0.94 ms with the integer kernels of 7 taps and 0.29 ms with the scaled ones; 11 taps 2.05 and 0.45 ms.
- [x] 2.3 End the ranges at the limit of the gradient type
  - Test: `libs/imgproc/tests/test_gradient.cpp::GradientTest.RangesDoNotWrap` -- fails today because the largest response is multiplied with the intensity and cut to `short`; uses a derivative whose response exceeds `short`, with each magnitude, and checks that a Sobel of 3 to 31 taps has the range its responses reach; and `libs/imgproc/tests/test_magnitude.cpp::MagnitudeTest.L1MaxScalesWithTheIntensity` -- fails today because one of the two cases ignores the intensity
  - Change: `libs/imgproc/include/imgproc/derivative_gradient.hpp`, `libs/imgproc/include/imgproc/magnitude.hpp`, `libs/imgproc/tests/test_gradient.cpp`, `libs/imgproc/tests/test_magnitude.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/imgproc/... //libs/edge/... //libs/lsd/...`
  - Outcome: `bazel test //libs/imgproc/... //libs/edge/... //libs/lsd/... //libs/algorithm/...`, 49 of 49 test targets pass. With the headers of `HEAD` restored, `RangesDoNotWrap`, `SobelRangeIsTheLargestResponse` and `L1MaxScalesWithTheIntensity` fail. The second holds for 3 to 31 taps that `gradientRange()` ends at the response to a step of 255: 1020, 12240 and, from 7 taps on, 32640.

## 3. WP-003 Give traced points and pattern pieces their place and direction

Depends: none
Touches: `libs/edge/include/edge/line_tracer.hpp`, `libs/edge/include/edge/edge_pattern.hpp`, `libs/edge/tests/test_line_tracer.cpp`, `libs/edge/tests/test_edge_linking.cpp`, `libs/lsd/tests/test_lsd_support.cpp`, `tools/cpp/doc-comments-baseline.txt`, `tools/cpp/api-docs-baseline.txt`, `docs/internal/backlog.md`

- [x] 3.1 Split points into segments at their gaps
  - Test: `libs/edge/tests/test_line_tracer.cpp::LineTracerTest.SplitsPointsAtGaps` -- fails today because `tracePoints` compares with the first point of a segment, so 20 pixels in a row give nothing; covers a gap of the allowed size and one more, a segment of exactly the smallest size and one less, the `id`, and a part of the points
  - Change: `libs/edge/include/edge/line_tracer.hpp`, `libs/edge/tests/test_line_tracer.cpp`, `tools/cpp/doc-comments-baseline.txt`, `tools/cpp/api-docs-baseline.txt`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/edge/...`, `uv run python -m tools.cpp.doc_comments libs/edge/include/edge/line_tracer.hpp`
  - Outcome: `bazel test //libs/imgproc/... //libs/edge/... //libs/lsd/... //libs/algorithm/...`, 49 of 49 test targets pass. With the header of `HEAD` restored, `SplitsPointsAtGaps` fails: no call finds a segment, since every fourth point starts a new one. No code of the repository calls these functions.
- [x] 3.2 Run every segment of `LsdEP` with the bright side on the left
  - Test: `libs/lsd/tests/test_lsd_support.cpp::LsdDirection/4.RunsWithTheBrightSideOnTheLeft` -- the suite gains `LsdEP`, which fails today because the pieces of a cut chain lose the flag for the reversed order
  - Change: `libs/edge/include/edge/edge_pattern.hpp`, `libs/lsd/tests/test_lsd_support.cpp`, `libs/edge/tests/test_edge_linking.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/edge/... //libs/lsd/...`
  - Outcome: `bazel test //libs/imgproc/... //libs/edge/... //libs/lsd/... //libs/algorithm/...`, 49 of 49 test targets pass. With the header of `HEAD` restored, `LsdDirection/4.RunsWithTheBrightSideOnTheLeft` fails with 16 of 20 segments on the left; now it is 20 of 20. The parts of a closed chain are no longer marked as closed, which would make `segment_sampler.hpp` leave out their last point: `EsdPatternTest.PartsOfAnOutlineAreReversedButNotClosed` in `libs/edge/tests/test_edge_linking.cpp` fails with the header of `HEAD`, and `WholeOutlineIsClosed` holds that an outline that is not cut keeps both flags.
