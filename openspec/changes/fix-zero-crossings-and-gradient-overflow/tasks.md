# Tasks

## 1. WP-001 Find the zero crossings the Laplacian holds

Depends: none
Touches: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`, `docs/internal/backlog.md`

- [ ] 1.1 Find a crossing over a single zero column as over a single zero row
  - Test: `libs/edge/tests/test_zc.cpp::ZCTest.SingleZeroCountsInBothDirections` -- fails today because `zc_base` tests the pixel to the right twice, so a minus, zero, plus step across columns has no seeds while its transposed image has them; also `ZCTest.TwoZerosAreNoCrossing`, which holds what the check is there for, in both directions
  - Change: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/edge/...`
- [ ] 1.2 Keep the zero crossings inside the image for every border
  - Test: `libs/edge/tests/test_zc.cpp::ZCTest.BorderBelowTheNeighborsActsAsTheSmallest` and `ZCTest.BorderCoveringTheImageFindsNothing` -- fail today because a border of 0 reads before the first row and one covering the image throws or runs past the last row; both cover `FastZC` and `PreciseZC` in every `process` and `processN` overload, the ones without a gradient included
  - Change: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/edge/...`, `bazel test --per_file_copt=libs/edge/tests/.*@-fsanitize=address --linkopt=-fsanitize=address //libs/edge:test_zc` (AddressSanitizer over the header code alone, so OpenCV is not rebuilt)
- [ ] 1.3 Compare a normalized gradient with the neighbor it points to
  - Test: `libs/edge/tests/test_zc.cpp::ZCTest.NormalizedGradientFindsTheSameCrossings` -- fails today because `FastZC::processN` rounds `ys * cols` and so reads another column for a tilted gradient, while `FastZC::process` on the same gradient finds every crossing
  - Change: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`
  - Validate: `bazel test //libs/edge/...`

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
