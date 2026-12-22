# Tasks

## 1. WP-001 A switched edge source that runs on the CPU

Depends: none
Covers: The switched edge source follows the backend policy; What the device cannot do equally stays on the CPU; The line detectors run on the switched edge source unchanged
Touches: `libs/gpu/**`, `libs/imgproc/include/imgproc/derivative_gradient.hpp`, `docs/internal/backlog.md`

- [ ] 1.1 Give `SwitchedGradient`'s device filters and its reasons to stay on the CPU a private home that a second stage can use
  - Test: none -- a move that `libs/gpu/tests/test_switched_gradient.cpp` covers already
  - Change: `libs/gpu/src/device_support.hpp`, `libs/gpu/src/device_derivatives.hpp`, `libs/gpu/src/gradient.cpp`, `libs/gpu/src/gradient_cuda.cpp`
  - Validate: `bazel test //libs/gpu:test_switched_gradient`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_gradient`
- [ ] 1.2 Follow the policy per image and equal the CPU edge source on the CPU
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::SwitchedEdgeSource` -- fails today because `gpu/edge_source.hpp` does not exist; the cases compare every result with the CPU source for both suppressions, change options and the policy between images, and check the reason for each cause to stay on the CPU
  - Change: `libs/gpu/include/gpu/edge_source.hpp`, `libs/gpu/include/gpu/detail/edge_stage.hpp`, `libs/gpu/src/edge_stage.cpp`, `libs/gpu/src/edge_stage_cuda.cpp`, `libs/gpu/src/device_edges.hpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/README.md`, `libs/imgproc/include/imgproc/derivative_gradient.hpp`, `libs/gpu/tests/test_switched_edge_source.cpp`
  - Validate: `bazel test //libs/gpu/... //libs/imgproc/... //libs/edge/...`, `python3 -m tools.ci.targets run lint-cpp format-check-cpp docs-cpp license-check core-build`
- [ ] 1.3 Find the same segments with each line detector on the switched edge source
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::SwitchedEdgeSourceDetectors` -- fails today because the type does not exist
  - Change: `libs/gpu/tests/test_switched_edge_source.cpp`, `libs/gpu/BUILD.bazel`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_switched_edge_source`

## 2. WP-002 The edge source on the device

Depends: WP-001
Covers: The device results equal the CPU results; The switched edge source follows the backend policy; The line detectors run on the switched edge source unchanged
Touches: `libs/gpu/**`

- [ ] 2.1 Compute the magnitude, the direction map and the seeds on a CUDA device, equal to the CPU's
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::SwitchedEdgeSourceOnDevice` -- fails today on a machine with a device, because the stage has no device path and the source reports the CPU; the cases compare every result with the CPU source over kernels, suppressions, borders, thresholds and image sizes, and run the detectors
  - Change: `libs/gpu/src/nms_kernel.hpp`, `libs/gpu/src/nms_kernel.cu`, `libs/gpu/src/edge_stage_cuda.cpp`, `libs/gpu/src/compaction_kernel.cu`, `libs/gpu/src/current_device.cuh`, `libs/gpu/README.md`, `libs/gpu/tests/test_switched_edge_source.cpp`
  - Validate: `bazel test //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:all`, `python3 -m tools.ci.targets run lint-cpp format-check-cpp docs-cpp`
