# Tasks

## 1. WP-001 The CPU classes give what a device path needs

Depends: none
Covers: The Laplace edge source gives access to its filter
Touches: `libs/imgproc/**`, `libs/edge/**`

- [x] 1.1 Give the kernels of the Laplacians and the Laplace source's filter and options
  - Test: `libs/imgproc/tests/test_laplace.cpp::LaplaceTest` -- fails today because `LaplaceSimple` and `LaplaceCV` have no `kernel`; `libs/edge/tests/test_edge_source_laplace.cpp` covers the source's options
  - Change: `libs/imgproc/include/imgproc/laplace.hpp`, `libs/imgproc/tests/test_laplace.cpp`, `libs/edge/include/edge/edge_source.hpp`, `libs/edge/tests/test_edge_source_laplace.cpp`, `libs/edge/README.md`
  - Validate: `bazel test //libs/imgproc/... //libs/edge/...`
  - Outcome: test-after (D-004); `bazel test //libs/imgproc/... //libs/edge/...` passed. Each kernel, correlated in `double`, gives its filter's response for `LaplaceSimple`, `LaplaceCV` of 1 to 9 taps and `LoG` of 3, 5 and 11. The new test found that `DerivativeGradient`'s default magnitude reads outside its memory; it uses another magnitude, and the backlog has the defect.

## 2. WP-002 The Laplace edge source on the device

Depends: WP-001
Covers: The switched edge source follows the backend policy; Zero crossings of a Laplacian on the device equal the CPU's; What the device cannot do equally for a Laplacian stays on the CPU
Touches: `libs/gpu/**`, `docs/internal/backlog.md`

- [x] 2.1 Find the zero crossings of a Laplacian where the policy says
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::SwitchedLaplaceSource` -- fails today because the type is refused at compile time; the device cases compare every result with the CPU source's
  - Change: `libs/gpu/include/gpu/edge_source.hpp`, `libs/gpu/include/gpu/detail/edge_stage.hpp`, `libs/gpu/src/edge_stage.cpp`, `libs/gpu/src/edge_stage_cuda.cpp`, `libs/gpu/src/device_edges.hpp`, `libs/gpu/src/device_derivatives.hpp`, `libs/gpu/src/laplace_kernel.hpp`, `libs/gpu/src/laplace_kernel.cu`, `libs/gpu/src/crossing_kernel.hpp`, `libs/gpu/src/crossing_kernel.cu`, `libs/gpu/src/magnitude_kernel.hpp`, `libs/gpu/src/magnitude_kernel.cu`, `libs/gpu/src/nms_kernel.hpp`, `libs/gpu/src/nms_kernel.cu`, `libs/gpu/README.md`, `docs/internal/backlog.md`, `libs/gpu/tests/test_switched_edge_source.cpp`
  - Validate: `bazel test //libs/gpu/... //libs/edge/... //libs/lsd/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:all`, `python3 -m tools.ci.targets run lint-cpp format-check-cpp docs-cpp license-check`
  - Outcome: test-after (D-004); without CUDA `//libs/gpu/... //libs/edge/... //libs/lsd/... //libs/imgproc/...` and with CUDA 12.6 `//libs/gpu:all` (13 of 13, device cases skipped) passed, and AddressSanitizer on the edge source test. `docs-cpp format-check-cpp lint-cpp lint-spell license-check`: exit 0; clang-tidy on the changed sources: 0 findings. On a GTX 1060 (CUDA 12.6, `LSFM_REQUIRE_CUDA_DEVICE=1`) at 89bc15b, on Windows and Linux: all 14 targets of the GPU command pass, `test_switched_edge_source` with 33 of 33 cases, none skipped, and 20 times in a row on Linux. At 1077abd, which adds test cases and comments, that test passes with 35 of 35 on both.
