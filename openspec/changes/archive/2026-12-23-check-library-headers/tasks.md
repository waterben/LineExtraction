# Tasks

## 1. WP-001 Constructors that call their own virtual members

Depends: none

- [x] 1.1 Name the class in the calls of the quadrature and phase-congruency filters
  - Test: `libs/imgproc/tests/test_pc_laplace.cpp::SetterRebuildsTheScaleDerivatives`, `libs/imgproc/tests/test_quadrature_pc.cpp::PCSqfSettersRebuildTheFilterBank` -- pass today, and fail when a setter no longer reaches the derived class
  - Change: `libs/imgproc/include/imgproc/**`, `libs/imgproc/tests/test_pc_laplace.cpp`, `libs/imgproc/tests/test_quadrature_pc.cpp`
  - Validate: `bazel test //libs/imgproc/...`
  - Outcome: 21 of 21 tests pass; 1,683 results of nine filters through every setter equal those of the old headers
- [x] 1.2 Name the class in the calls of the descriptor creators
  - Test: none -- the constructors run the same member as before
  - Change: `libs/lfd/include/lfd/**`
  - Validate: `bazel test //libs/lfd/...`
  - Outcome: all pass

## 2. WP-002 Headers no target compiles

Depends: none

- [x] 2.1 Compile the five headers with the libraries' flags
  - Test: `libs/edge/tests/test_segment_sampler.cpp`, `libs/lfd/tests/test_line_matching.cpp`, `libs/lsd/tests/test_lsd_edta.cpp`, `libs/utility/tests/test_camera_utilities.cpp` -- fail today because the headers have warnings, and `segment_sampler.hpp` errors
  - Change: `libs/edge/include/edge/segment_sampler.hpp`, `libs/lfd/include/lfd/lineMatching.hpp`, `libs/lfd/include/lfd/FeatureTools.hpp`, `libs/lsd/include/lsd/lsd_edta.hpp`, `libs/utility/include/utility/camera_utilities.hpp`, `libs/edge/tests/test_segment_sampler.cpp`, `libs/lfd/tests/test_line_matching.cpp`, `libs/lsd/tests/test_lsd_edta.cpp`, `libs/utility/tests/test_camera_utilities.cpp`
  - Validate: `bazel test //libs/edge/... //libs/lfd/... //libs/lsd/... //libs/utility/...`
  - Outcome: all pass with GCC and Clang; a header alone needed more under GCC, a deleted copy in `AdaptiveSegmentSampler`
- [x] 2.2 Parse the five headers on their own
  - Test: `tools/cpp/tests/test_doc_comments.py::test_a_wrapper_finds_the_library_header_of_its_own_name` -- fails today because the wrapper includes itself
  - Change: `libs/imgproc/include/imgproc/magnitude.hpp`, `libs/lsd/include/lsd/**`, `libs/edge/include/edge/segment_sampler.hpp`, `tools/cpp/doc_comments.py`, `tools/cpp/tests/test_doc_comments.py`, `tools/cpp/doc-comments-baseline.txt`
  - Validate: `python3 -m tools.ci.targets run doc-check-cpp`
  - Outcome: no header fails to parse; the 46 comments the check could not see before are fixed, so the list only lost its five lines

## 3. WP-003 Clang-tidy on the headers

Depends: WP-001, WP-002

- [x] 3.1 Fix the findings
  - Test: none -- the results stay the same, held by the existing tests
  - Change: `libs/**`
  - Validate: `bazel test //...`
  - Outcome: 108 pass and 1 is skipped, the CUDA test; 540 results of the detectors, edge maps, splits, interpolators and means on six images equal those of the old headers
- [x] 3.2 Analyze the headers in the gate
  - Test: `tools/cpp/tests/test_cpp_tools.py::test_a_vendored_include_directory_is_a_system_one` -- fails today because the function does not exist
  - Change: `.clang-tidy`, `tools/cpp/clang_tidy.py`, `tools/cpp/compile_commands.py`, `tools/cpp/tests/test_cpp_tools.py`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run typecheck-cpp`
  - Outcome: 128 files, 0 with findings, with the pinned clang-tidy 21.1.6 over the gate's own compile database, run in two parts: 98 files, then the 30 that had a finding again after its fix. The gate as one command is left to CI
