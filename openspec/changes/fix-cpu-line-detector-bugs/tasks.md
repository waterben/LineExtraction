# Tasks

## 1. WP-001 Link every edge and stay inside the image

Depends: none

- [x] 1.1 Follow edge pixels of direction 0 in the binary hysteresis map
  - Test: `libs/edge/tests/test_hysteresis.cpp::HysteresisTest.BinaryFollowsDirectionZero` -- fails today because direction 0 converts to the same `uchar` as -1; also `HysteresisTest.BinaryMatchesDirectionMap`, which compares the pixels with those of `hysteresis` over all eight directions
  - Change: `libs/edge/include/edge/hysteresis.hpp`, `libs/edge/tests/test_hysteresis.cpp`
  - Validate: `bazel test //libs/edge/... //libs/lsd/...`
  - Outcome: `bazel test //libs/edge/... //libs/lsd/...`, 17 of 17 test targets pass (`test_hysteresis` 14 of 14 tests). With the headers of `HEAD` restored over `hysteresis.hpp` and `nms.hpp`, `bazel test --keep_going //libs/edge:test_hysteresis //libs/edge:test_nms` fails `BinaryFollowsDirectionZero` and `BinaryMatchesDirectionMap` and passes the other 12. The tests assert that `hysteresis_binary` follows edge pixels of direction 0, and that it marks and visits, in the same order, the pixels of `hysteresis` and `hysteresis_edgels` over all eight directions. The comment in the test file that called `hysteresis()` unsafe to test is removed.
- [x] 1.2 Keep the suppression inside the image for every border
  - Test: `libs/edge/tests/test_nms.cpp::NMSTest.BorderBelowOneActsAsOne` and `NMSTest.BorderCoveringTheImageFindsNothing` -- fail today because a border of 0 reads row -1 and one covering the image throws or runs past the last row; both cover `FastNMS8`, `FastNMS4` and `PreciseNMS` in each of their `process` overloads
  - Change: `libs/edge/include/edge/nms.hpp`, `libs/edge/tests/test_nms.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/edge/...`, `bazel test --per_file_copt=libs/edge/tests/.*@-fsanitize=address --linkopt=-fsanitize=address //libs/edge:test_nms` (AddressSanitizer over the header code alone, so OpenCV is not rebuilt)
  - Outcome: `bazel test //libs/edge/...`, 9 of 9 test targets pass (`test_nms` 8 of 8 tests). `bazel test '--per_file_copt=libs/edge/tests/.*@-fsanitize=address' --linkopt=-fsanitize=address //libs/edge:test_nms` passes. With the headers of `HEAD` restored, `BorderBelowOneActsAsOne` fails for `FastNMS8`, `FastNMS4` (other edges and maximum for a border of 0, an OpenCV exception for a negative one) and `PreciseNMS` (an OpenCV range assertion), and `BorderCoveringTheImageFindsNothing` fails for all three (a crash for the fast variants, a range assertion for `PreciseNMS`); temporary per-class tests, removed afterwards, showed each class on its own. The tests assert that a border below 1 gives the map, seeds and maximum of border 1, and that a covering border gives a map of -1, no seeds and a maximum of 0, in all six `process` calls of each class. Outside the planned paths, `tools/cpp/doc-comments-baseline.txt` loses one `setBorder has no /// comment` line, which the doc check reported as stale because the suppression no longer instantiates that overload: `uv run python -m tools.cpp.doc_comments` then passes with no new finding. `uv run clang-format --dry-run --Werror` on the four changed C++ files and `uv run python -m tools.cpp.clang_tidy --files libs/edge/tests/test_nms.cpp libs/edge/tests/test_hysteresis.cpp` are clean.
- [x] 1.3 Clear the direction map where `PreciseZC` finds no gradient
  - Test: `libs/edge/tests/test_zc.cpp::ZCTest.PreciseClearsPixelsWithoutGradient` -- fails today because the gradient overloads skip such a pixel before they write its map entry; a stale 0 there, which `hysteresis_binary` ignored, counts as an edge since 1.1
  - Change: `libs/edge/include/edge/zc.hpp`, `libs/edge/tests/test_zc.cpp`
  - Validate: `bazel test //libs/edge/...`
  - Outcome: `bazel test //libs/edge/...`, 9 of 9 test targets pass. With the header of `HEAD` restored, `bazel test //libs/edge:test_zc` fails the new test for both overloads, with 20 of the interior pixels still 0. The test asserts that a pixel without a gradient gets -1 whatever its entry held.

## 2. WP-002 Make the detector with its own edge source usable

Depends: WP-001

- [x] 2.1 Compile and run `LsdLdES` with `LdHough`
  - Test: `libs/lsd/tests/test_lsd_ld.cpp::LsdLdTest.SeparateEdgeSourceFindsTheLine` -- fails today because the class does not compile; also `LsdLdTest.SeparateEdgeSourceKeepsItsFlagsAndThresholds`, `LsdLdTest.SeparateEdgeSourceImageDataMatchesItsDescriptor` and `LsdLdTest.FollowsAWeakEdgeOfDirectionZero`, which traces a weak horizontal edge from one strong part of it with `LsdHough`
  - Change: `libs/lsd/include/lsd/lsd_ld.hpp`, `libs/lsd/tests/test_lsd_ld.cpp`
  - Validate: `bazel test //libs/lsd/...`
  - Outcome: `bazel test //libs/lsd/...`, 9 of 9 test targets pass (`test_lsd_ld` 4 of 4 tests). Against the header of `HEAD` the new test does not compile: `LdHough<float>` has no member `process`, `imageData()` changes a member that is not `mutable`, and the `line_flags` bind does not convert for a non-default `ESOURCE`. With `git show origin/main:libs/edge/include/edge/hysteresis.hpp` over `hysteresis.hpp` (restored from `HEAD` afterwards), `FollowsAWeakEdgeOfDirectionZero` fails with a longest segment of 71 pixels against the 190 asked, and the other 3 pass. The tests assert that `LsdLdES` finds one segment, with its row, extent and length, under each combination of the two flags, and that its points match its indexes; that the constructor's flags and thresholds are stored and reach both edge sources, also with a non-default `ESOURCE`; that `imageData()` matches its descriptor in size and layer types; and that `LsdHough` follows a weak edge of direction 0 along its whole length. `uv run clang-format --dry-run --Werror` on the two C++ files and `uv run python -m tools.cpp.clang_tidy --files libs/lsd/tests/test_lsd_ld.cpp` are clean; `uv run python -m tools.cpp.doc_comments` passes with the baseline unchanged. The tests set `hough_rho` to 1: `LineTracer` searches for edge pixels along a line's main axis only, so a Hough line that the default of 1.5 rounds off the edge's row traces nothing.
