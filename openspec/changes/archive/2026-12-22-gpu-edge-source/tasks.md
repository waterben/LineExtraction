# Tasks

## 1. WP-001 A switched edge source that runs on the CPU

Depends: none
Covers: The switched edge source follows the backend policy; What the device cannot do equally stays on the CPU; The line detectors run on the switched edge source unchanged
Touches: `libs/gpu/**`, `libs/imgproc/include/imgproc/derivative_gradient.hpp`, `docs/internal/backlog.md`

- [x] 1.1 Give `SwitchedGradient`'s device filters and its reasons to stay on the CPU a private home that a second stage can use
  - Test: none -- a move that `libs/gpu/tests/test_switched_gradient.cpp` covers already
  - Change: `libs/gpu/src/device_support.hpp`, `libs/gpu/src/device_support.cpp`, `libs/gpu/src/device_derivatives.hpp`, `libs/gpu/src/device_derivatives.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/src/gradient.cpp`, `libs/gpu/src/gradient_cuda.cpp`
  - Validate: `bazel test //libs/gpu:test_switched_gradient`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_gradient`
  - Outcome: test-after; `test_switched_gradient` passed without CUDA, with CUDA 12.6 (no device here, `DeviceMatchesCpu` skipped), and on a GTX 1060 on Windows and Linux at 546c2df with `LSFM_REQUIRE_CUDA_DEVICE=1`, 13 of 13 cases, `DeviceMatchesCpu` included. The image and kernel checks and their texts moved unchanged.
- [x] 1.2 Follow the policy per image and equal the CPU edge source on the CPU
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::SwitchedEdgeSource` -- fails today because `gpu/edge_source.hpp` does not exist; the cases compare every result with the CPU source for both suppressions, change options and the policy between images, and check the reason for each cause to stay on the CPU
  - Change: `libs/gpu/include/gpu/edge_source.hpp`, `libs/gpu/include/gpu/detail/edge_stage.hpp`, `libs/gpu/src/edge_stage.cpp`, `libs/gpu/src/edge_stage_cuda.cpp`, `libs/gpu/src/device_edges.hpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/README.md`, `libs/imgproc/include/imgproc/derivative_gradient.hpp`, `libs/gpu/tests/test_switched_edge_source.cpp`
  - Validate: `bazel test //libs/gpu/... //libs/imgproc/... //libs/edge/...`, `python3 -m tools.ci.targets run lint-cpp format-check-cpp docs-cpp license-check core-build`
  - Outcome: test-after; the header and the test were written together. `bazel test //libs/gpu/... //libs/imgproc/... //libs/edge/...`: 44 of 44. `lint-cpp format-check-cpp docs-cpp license-check`: exit 0. `core-build` on the merge with `cuda`: 96 of 96. `tools.cpp.clang_tidy --files` on the six sources and the test: 0 findings. `WhatTheDeviceCannotDoEquallyStaysOnTheCpu` failed on the GTX 1060 at 546c2df: its case for the kernel's reach used 5 taps on a 3-pixel-wide image, which the device can do. It uses 7 taps now and checks the reason. On the merge with `cuda` (723f393) the test passes with its 15 cases on the GTX 1060 on Windows and Linux, none skipped, and under `--config=ubsan`, where the device cases do not exist (60cf5a5). Beside `Change:`: `libs/gpu/src/device_support.cpp`.
- [x] 1.3 Find the same segments with each line detector on the switched edge source
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::SwitchedEdgeSourceDetectors` -- fails today because the type does not exist
  - Change: `libs/gpu/tests/test_switched_edge_source.cpp`, `libs/gpu/BUILD.bazel`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_switched_edge_source`
  - Outcome: test-after; `FindTheSameSegmentsOnTheCpu` passed: `LsdEL`, `LsdEP`, `LsdHoughP` and `LsdHough` give the default source's segments, compared point by point, and each finds at least one. `LsdLdES` compiles with no edge source, its default included; the backlog says so.

## 2. WP-002 The edge source on the device

Depends: WP-001
Covers: The device results equal the CPU results; The switched edge source follows the backend policy; The line detectors run on the switched edge source unchanged
Touches: `libs/gpu/**`

- [x] 2.1 Compute the magnitude, the direction map and the seeds on a CUDA device, equal to the CPU's
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::SwitchedEdgeSourceOnDevice` -- fails today on a machine with a device, because the stage has no device path and the source reports the CPU; the cases compare every result with the CPU source over kernels, suppressions, borders, thresholds and image sizes, and run the detectors
  - Change: `libs/gpu/src/nms_kernel.hpp`, `libs/gpu/src/nms_kernel.cu`, `libs/gpu/src/edge_stage_cuda.cpp`, `libs/gpu/src/compaction_kernel.cu`, `libs/gpu/src/current_device.cuh`, `libs/gpu/README.md`, `libs/gpu/tests/test_switched_edge_source.cpp`
  - Validate: `bazel test //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:all`, `python3 -m tools.ci.targets run lint-cpp format-check-cpp docs-cpp`
  - Outcome: test-after; without CUDA 11 of 11 targets of `//libs/gpu/...`, with CUDA 12.6 and no device 10 of 10 of `//libs/gpu:all`, the `SwitchedEdgeSourceOnDevice` cases skipped. `lint-cpp format-check-cpp docs-cpp`: exit 0; the `.cu` and `.cuh` files are formatted by hand. On a GTX 1060 (CUDA 12.6, `LSFM_REQUIRE_CUDA_DEVICE=1`) on Windows and Linux at 546c2df the five device cases of that commit passed: every result equal to the CPU source's over kernels, suppressions, thresholds, borders and sizes, and the same segments from the four detectors. At 723f393, with the kernel changing between images and a Gaussian added, all 12 targets of the GPU command pass on both systems.
