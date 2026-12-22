# Tasks

## 1. WP-001 Link every edge and stay inside the image

Depends: none

- [ ] 1.1 Follow edge pixels of direction 0 in the binary hysteresis map
  - Test: `libs/edge/tests/test_hysteresis.cpp::HysteresisTest.BinaryFollowsDirectionZero` -- fails today because direction 0 converts to the same `uchar` as -1; also `HysteresisTest.BinaryMatchesDirectionMap`, which compares the pixels with those of `hysteresis` over all eight directions
  - Change: `libs/edge/include/edge/hysteresis.hpp`, `libs/edge/tests/test_hysteresis.cpp`
  - Validate: `bazel test //libs/edge/... //libs/lsd/...`
- [ ] 1.2 Keep the suppression inside the image for every border
  - Test: `libs/edge/tests/test_nms.cpp::NMSTest.BorderBelowOneActsAsOne` and `NMSTest.BorderCoveringTheImageFindsNothing` -- fail today because a border of 0 reads row -1 and one covering the image throws or runs past the last row; both cover `FastNMS8`, `FastNMS4` and `PreciseNMS` in each of their `process` overloads
  - Change: `libs/edge/include/edge/nms.hpp`, `libs/edge/tests/test_nms.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/edge/...`, `bazel test --per_file_copt=libs/edge/tests/.*@-fsanitize=address --linkopt=-fsanitize=address //libs/edge:test_nms` (AddressSanitizer over the header code alone, so OpenCV is not rebuilt)

## 2. WP-002 Make the detector with its own edge source usable

Depends: WP-001

- [ ] 2.1 Compile and run `LsdLdES` with `LdHough`
  - Test: `libs/lsd/tests/test_lsd_ld.cpp::LsdLdTest.SeparateEdgeSourceFindsTheLine` -- fails today because the class does not compile; also `LsdLdTest.SeparateEdgeSourceKeepsItsFlagsAndThresholds`, `LsdLdTest.SeparateEdgeSourceImageDataMatchesItsDescriptor` and `LsdLdTest.FollowsAWeakEdgeOfDirectionZero`, which traces a weak horizontal edge from one strong part of it with `LsdHough`
  - Change: `libs/lsd/include/lsd/lsd_ld.hpp`, `libs/lsd/tests/test_lsd_ld.cpp`
  - Validate: `bazel test //libs/lsd/...`
