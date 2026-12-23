# Tasks

## 1. WP-001 Sampling inside the image

Depends: none

- [x] 1.1 Interpolate a position just outside the image with the border
  - Test: `libs/imgproc/tests/test_interpolate.cpp::JustOutsideTheImage` -- fails today because the cast rounds toward 0
  - Change: `libs/imgproc/include/imgproc/interpolate.hpp`, `libs/imgproc/tests/test_interpolate.cpp`
  - Validate: `bazel test //libs/imgproc:test_interpolate`
  - Outcome: `JustOutsideTheImage` passes, and fails with the old header.
- [x] 1.2 Keep `FastMean` inside the image and on the line
  - Test: `libs/imgproc/tests/test_mean.cpp::FastMeanStaysInsideTheImage` -- fails today because the samples come from the untrimmed line
  - Change: `libs/imgproc/include/imgproc/mean.hpp`, `libs/imgproc/tests/test_mean.cpp`
  - Validate: `bazel test //libs/imgproc:test_mean //libs/algorithm/...`
  - Outcome: 7 of 7 test targets pass; all `FastMeanTest` tests fail with the old header. The pixels around the test image are not a number, so a read outside shows even with no weight.
- [x] 1.3 Clamp the variance of `GchGradImgInterpolate`
  - Test: `libs/lfd/tests/test_generic_descriptor.cpp::OneBandOfEqualValuesHasNoDeviation` -- fails today with NaN for float gradients of equal value
  - Change: `libs/lfd/include/lfd/GenericDescriptor.hpp`, `libs/lfd/tests/test_generic_descriptor.cpp`
  - Validate: `bazel test //libs/lfd:test_generic_descriptor`
  - Outcome: the extended test passes, and fails with the old header.

## 2. WP-002 Rules of the matchers

Depends: none

- [x] 2.1 Compare the angles of the motion filter around the circle and use its distance
  - Test: `libs/lfd/tests/test_motion_line_matcher.cpp::FilterComparesAnglesAroundTheCircle` -- fails today because the difference is 358 degrees
  - Change: `libs/lfd/include/lfd/MotionLineFilter.hpp`, `libs/lfd/include/lfd/MotionLineMatcher.hpp`, `libs/lfd/include/lfd/MotionPointMatcher.hpp`, `libs/lfd/tests/test_motion_line_matcher.cpp`, `libs/lfd/tests/test_point_matchers.cpp`, `libs/lfd/README.md`
  - Validate: `bazel test //libs/lfd:test_motion_line_matcher //libs/lfd:test_point_matchers`
  - Outcome: both pass; the four new tests fail with the old headers.
- [x] 2.2 Use the descriptor distance threshold of the stereo matchers
  - Test: `libs/lfd/tests/test_stereo_line_matcher.cpp::DistanceThresholdRejectsMatches` -- fails today because nothing reads the threshold
  - Change: `libs/lfd/include/lfd/StereoLineMatcher.hpp`, `libs/lfd/include/lfd/StereoPointMatcher.hpp`, `libs/lfd/include/lfd/StereoLineFilter.hpp`, `libs/lfd/tests/test_stereo_line_matcher.cpp`, `libs/lfd/tests/test_point_matchers.cpp`, `libs/lfd/README.md`, `libs/lfd/python/src/lfd_binding.cpp`
  - Validate: `bazel test //libs/lfd/...`
  - Outcome: 10 of 10 pass; the new stereo tests fail with the old headers. The line test is the first target to compile `StereoLineFilter.hpp` with the library's warnings, so two implicit conversions there became explicit.
- [x] 2.3 Keep the two images of `PairwiseLineMatcher` apart
  - Test: `libs/lfd/tests/test_pairwise_line_matcher.cpp::MatchesATurnedImage` -- fails today because the side in the right image uses the left line's direction
  - Change: `libs/lfd/include/lfd/PairwiseLineMatcher.hpp`, `libs/lfd/tests/test_pairwise_line_matcher.cpp`
  - Validate: `bazel test //libs/lfd:test_pairwise_line_matcher`
  - Outcome: passes; `MatchesATurnedImage` fails with the old direction and `MatchesAScaledImage` with the old length.

## 3. WP-003 Matching before and after

Depends: WP-001, WP-002

- [x] 3.1 Compare the matching with the version before the change
  - Test: none -- a measurement on images that stay out of the repository
  - Change: `docs/internal/backlog.md`
  - Validate: none -- the outcome holds the numbers of both versions
  - Outcome: right matches and precision, before -> after, on 15 Middlebury pairs and 50 photos moved or rotated by a known amount. Motion filter with the movement known: 3270, 0.816 -> 3357, 0.824 (large movement) and 3791, 0.834 -> 3845, 0.841 (small); with `distTh` 40 now 3476, 0.864 and 3984, 0.880. Pairwise: large movement 3980, 0.938 -> 4354, 0.935; small 5031, 0.940 -> 4977, 0.937; rotated by 10, 45 and 90 degrees 2197, 655 and 361 -> 4444, 3274 and 3619 at 0.94 to 0.95; stereo 2883, 0.943 -> 3157, 0.946. Stereo matcher without a threshold: 3553, 0.854, unchanged; with `distTh` 5000, 1000 and 200 the precision is 0.886, 0.909 and 0.922 with 3118, 2389 and 1340 right matches. Only the pairwise matcher at a small movement has fewer right matches, by 1 percent.
