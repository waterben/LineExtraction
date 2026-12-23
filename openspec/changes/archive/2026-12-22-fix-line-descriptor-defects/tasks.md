# Tasks

## 1. WP-001 Sampling helpers

Depends: none

- [x] 1.1 Interpolate rows above and below the image from the border
  - Test: `libs/imgproc/tests/test_interpolate.cpp::LinearReadsBorderRows` -- fails today because the row index is not checked where only `x` has a fraction
  - Change: `libs/imgproc/include/imgproc/interpolate.hpp`, `libs/imgproc/tests/test_interpolate.cpp`
  - Validate: `bazel test //libs/imgproc:test_interpolate`
  - Outcome: passes; without the row check the test reads 1000, the pixel past the image, instead of 1.5 (`bazel test -c opt //libs/imgproc:test_interpolate`)
- [x] 1.2 Create image and gradient descriptors for a `LineSegment`
  - Test: `libs/lfd/tests/test_generic_descriptor.cpp::ImageMatchesDirectSums` -- fails today because the helpers assign its points to `cv::Point_`
  - Change: `libs/lfd/include/lfd/GenericDescriptor.hpp`, `libs/lfd/tests/test_generic_descriptor.cpp`
  - Validate: `bazel test //libs/lfd:test_generic_descriptor`
  - Outcome: passes; both helpers equal sums over positions computed from the end points. The test of one band found NaN from a variance rounded below 0, now 0
- [x] 1.3 Remove the mean and iterate helpers
  - Test: none -- removes code no target can use
  - Change: `libs/lfd/include/lfd/GenericDescriptor.hpp`, `libs/lfd/README.md`, `examples/lfd/src/dsc_test.cpp`
  - Validate: `bazel build //libs/lfd/... //examples/lfd/...`
  - Outcome: builds

## 2. WP-002 Options of the matchers and filters

Depends: none

- [x] 2.1 Apply an option set through `OptionManager`
  - Test: `libs/lfd/tests/test_matcher_options.cpp::StereoLineFilterAppliesOptions` -- fails today because the value never reaches the class
  - Change: `libs/lfd/include/lfd/GlobalRotationFilter.hpp`, `libs/lfd/include/lfd/StereoLineFilter.hpp`, `libs/lfd/include/lfd/StereoLineMatcher.hpp`, `libs/lfd/include/lfd/StereoPointFilter.hpp`, `libs/lfd/include/lfd/StereoPointMatcher.hpp`, `libs/lfd/include/lfd/MotionLineFilter.hpp`, `libs/lfd/include/lfd/MotionLineMatcher.hpp`, `libs/lfd/include/lfd/MotionPointFilter.hpp`, `libs/lfd/include/lfd/MotionPointMatcher.hpp`, `libs/lfd/include/lfd/FeatureMatcher.hpp`, `libs/lfd/include/lfd/FeatureDescriptorLBD.hpp`, `libs/lfd/tests/test_matcher_options.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/lfd/...`
  - Outcome: 6 of 6 test targets pass, the existing ones unedited

## 3. WP-003 Headers without hidden defects

Depends: WP-001, WP-002

- [x] 3.1 Compile `MotionPointMatcher.hpp` and `PairwiseLineMatcher.hpp` on their own
  - Test: `libs/lfd/tests/test_point_matchers.cpp::MotionMatchesShiftedPoints` -- fails today because the header does not declare what it uses
  - Change: `libs/lfd/include/lfd/MotionPointMatcher.hpp`, `libs/lfd/include/lfd/MotionPointFilter.hpp`, `libs/lfd/include/lfd/PairwiseLineMatcher.hpp`, `libs/lfd/BUILD.bazel`, `libs/lfd/tests/test_point_matchers.cpp`, `libs/lfd/tests/test_pairwise_line_matcher.cpp`, `tools/cpp/doc-comments-baseline.txt`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run doc-check-cpp`
  - Outcome: both headers parse; the full run left findings on `PairwiseLineMatcher.hpp` and one fixed line of the list, and after their fix the check of the changed headers passes
- [x] 3.2 Build without `system_include_paths`
  - Test: `libs/geometry/tests/test_plane.cpp::RotateAroundOriginAndPivot` -- fails today because a rotation given as a vector does not compile; for the rest `-Werror` is the test, since it rejects the headers once the feature is gone
  - Change: `.bazelrc`, `libs/lfd/include/lfd/**`, `libs/lfd/tests/test_motion_line_matcher.cpp`, `libs/edge/include/edge/**`, `libs/eval/include/eval/results.hpp`, `libs/geometry/include/geometry/**`, `libs/geometry/tests/test_plane.cpp`, `libs/lsd/include/lsd/**`, `docs/internal/backlog.md`
  - Validate: `bazel test //...`
  - Outcome: 101 tests pass and 1 is skipped; `//libs/...` also builds with clang, and all of it with the Qt5, OpenGL and cppoptlib flags
