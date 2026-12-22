# Tasks

## 1. WP-001 Sampling inside the image

Depends: none

- [ ] 1.1 Interpolate a position just outside the image with the border
  - Test: `libs/imgproc/tests/test_interpolate.cpp::JustOutsideTheImage` -- fails today because the cast rounds toward 0
  - Change: `libs/imgproc/include/imgproc/interpolate.hpp`, `libs/imgproc/tests/test_interpolate.cpp`
  - Validate: `bazel test //libs/imgproc:test_interpolate`
- [ ] 1.2 Keep `FastMean` inside the image and on the line
  - Test: `libs/imgproc/tests/test_mean.cpp::FastMeanStaysInsideTheImage` -- fails today because the samples come from the untrimmed line
  - Change: `libs/imgproc/include/imgproc/mean.hpp`, `libs/imgproc/tests/test_mean.cpp`
  - Validate: `bazel test //libs/imgproc:test_mean //libs/algorithm/...`
- [ ] 1.3 Clamp the variance of `GchGradImgInterpolate`
  - Test: `libs/lfd/tests/test_generic_descriptor.cpp::OneBandOfEqualValues` -- fails today with NaN for float gradients of equal value
  - Change: `libs/lfd/include/lfd/GenericDescriptor.hpp`, `libs/lfd/tests/test_generic_descriptor.cpp`
  - Validate: `bazel test //libs/lfd:test_generic_descriptor`

## 2. WP-002 Rules of the matchers

Depends: none

- [ ] 2.1 Compare the angles of the motion filter around the circle and use its distance
  - Test: `libs/lfd/tests/test_motion_line_matcher.cpp::FilterComparesAnglesAroundTheCircle` -- fails today because the difference is 358 degrees
  - Change: `libs/lfd/include/lfd/MotionLineFilter.hpp`, `libs/lfd/include/lfd/MotionLineMatcher.hpp`, `libs/lfd/include/lfd/MotionPointMatcher.hpp`, `libs/lfd/tests/test_motion_line_matcher.cpp`, `libs/lfd/tests/test_point_matchers.cpp`, `libs/lfd/README.md`
  - Validate: `bazel test //libs/lfd:test_motion_line_matcher //libs/lfd:test_point_matchers`
- [ ] 2.2 Use the descriptor distance threshold of the stereo matchers
  - Test: `libs/lfd/tests/test_stereo_line_matcher.cpp::DistanceThresholdRejectsMatches` -- fails today because nothing reads the threshold
  - Change: `libs/lfd/include/lfd/StereoLineMatcher.hpp`, `libs/lfd/include/lfd/StereoPointMatcher.hpp`, `libs/lfd/tests/test_stereo_line_matcher.cpp`, `libs/lfd/tests/test_point_matchers.cpp`, `libs/lfd/README.md`, `libs/lfd/python/src/lfd_binding.cpp`
  - Validate: `bazel test //libs/lfd/...`
- [ ] 2.3 Keep the two images of `PairwiseLineMatcher` apart
  - Test: `libs/lfd/tests/test_pairwise_line_matcher.cpp::MatchesARotatedImage` -- fails today because the side in the right image uses the left line's direction
  - Change: `libs/lfd/include/lfd/PairwiseLineMatcher.hpp`, `libs/lfd/tests/test_pairwise_line_matcher.cpp`
  - Validate: `bazel test //libs/lfd:test_pairwise_line_matcher`

## 3. WP-003 Matching before and after

Depends: WP-001, WP-002

- [ ] 3.1 Compare the matching with the version before the change
  - Test: none -- a measurement on images that stay out of the repository
  - Change: `docs/internal/backlog.md`
  - Validate: none -- the outcome holds the numbers of both versions
