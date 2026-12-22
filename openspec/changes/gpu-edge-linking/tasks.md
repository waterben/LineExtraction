# Tasks

## 1. WP-001 Otsu threshold and maximum on the device

Depends: none
Covers: An Otsu threshold and the maximum magnitude without a download; A failing device does not fail what follows an image
Touches: `libs/gpu/**`, `libs/edge/**`, `docs/internal/backlog.md`

- [ ] 1.1 Let `ThresholdOtsu` find the threshold of a counted histogram
  - Test: `libs/edge/tests/test_threshold_estimator.cpp::ThresholdOtsu` -- fails today because the function does not exist
  - Change: `libs/edge/include/edge/threshold_estimator.hpp`, `libs/edge/tests/test_threshold_estimator.cpp`
  - Validate: `bazel test //libs/edge/...`
- [ ] 1.2 Give the Otsu threshold and the maximum of the last image from the device
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::SwitchedEdgeSource` -- fails today because `threshold` does not exist; the device cases compare it over bins, precisions and ranges
  - Change: `libs/gpu/src/magnitude_kernel.hpp`, `libs/gpu/src/magnitude_kernel.cu`, `libs/gpu/src/device_image.hpp`, `libs/gpu/src/device_image.cuh`, `libs/gpu/src/nms_kernel.hpp`, `libs/gpu/src/nms_kernel.cu`, `libs/gpu/src/device_edges.hpp`, `libs/gpu/src/edge_stage.cpp`, `libs/gpu/src/edge_stage_cuda.cpp`, `libs/gpu/include/gpu/detail/edge_stage.hpp`, `libs/gpu/include/gpu/edge_source.hpp`, `libs/gpu/README.md`, `libs/gpu/tests/test_switched_edge_source.cpp`
  - Validate: `bazel test //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:all`, `python3 -m tools.ci.targets run lint-cpp format-check-cpp docs-cpp`

## 2. WP-002 Hysteresis on the device

Depends: WP-001
Covers: Hysteresis on the device equals the CPU's; A failing device does not fail what follows an image
Touches: `libs/gpu/**`, `libs/edge/include/edge/edge_source.hpp`, `docs/internal/backlog.md`

- [ ] 2.1 Link the edges of an image on the device
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::SwitchedEdgeSourceOnDevice` -- fails today because the stage cannot link; the cases compare both maps with the CPU's over the images of the other cases and a winding edge
  - Change: `libs/gpu/src/linking_kernel.hpp`, `libs/gpu/src/linking_kernel.cu`, `libs/gpu/src/device_edges.hpp`, `libs/gpu/src/edge_stage.cpp`, `libs/gpu/src/edge_stage_cuda.cpp`, `libs/gpu/include/gpu/detail/edge_stage.hpp`, `libs/gpu/include/gpu/edge_source.hpp`, `libs/edge/include/edge/edge_source.hpp`, `libs/gpu/README.md`, `docs/internal/backlog.md`, `libs/gpu/tests/test_switched_edge_source.cpp`
  - Validate: `bazel test //libs/gpu/... //libs/edge/... //libs/lsd/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:all`, `python3 -m tools.ci.targets run lint-cpp format-check-cpp docs-cpp license-check`
