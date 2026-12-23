# Tasks

## 1. WP-001 Give the CPU's new results on the device

Depends: none
Covers: What the device cannot do as the CPU does stays there; What the device cannot do as the CPU does for a Laplacian stays there; The device results equal the CPU results; Zero crossings of a Laplacian on the device equal the CPU's

- [x] 1.1 Suppress saturated derivatives as the CPU does and take them on the device
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::EqualsTheCpuSourceOnSaturatedDiagonals`, `EqualsTheCpuSourceForEveryKernelAndSuppression` with 7 and 9 taps, `TakesDerivativesWhoseSumsAreExact` -- fails today because a response above 27 145 stays on the CPU
  - Change: `libs/gpu/src/nms_kernel.cu`, `libs/gpu/src/nms_kernel.hpp`, `libs/gpu/src/magnitude_kernel.cu`, `libs/gpu/src/edge_stage.cpp`, `libs/gpu/include/gpu/edge_source.hpp`, `libs/gpu/tests/test_switched_edge_source.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_switched_edge_source`
- [x] 1.2 Find the zero crossings next to a single zero, and bound the borders as the CPU does
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::FindsZeroCrossingsNextToZeros`, `FindsTheZeroCrossingsOfTheCpuSource` with borders of -1 to 3, `ABorderThatLeavesNoPixelRunsOnTheCpu` and `ABorderBelowOneIsNoReasonForTheCpu` -- fails today because the kernel drops a crossing that ends in a zero and small borders stay on the CPU
  - Change: `libs/gpu/src/crossing_kernel.cu`, `libs/gpu/src/crossing_kernel.hpp`, `libs/gpu/src/edge_stage.cpp`, `libs/gpu/include/gpu/detail/edge_stage.hpp`, `libs/gpu/tests/test_switched_edge_source.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_switched_edge_source`
- [x] 1.3 Run the device cases on a GTX 1060, on Linux and on Windows
  - Test: none -- records the run of the cases 1.1 and 1.2 name on a device, which no CI job of this branch has
  - Change: `openspec/changes/gpu-follow-overflow-fixes/tasks.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --test_env=LSFM_REQUIRE_CUDA_DEVICE=1 //libs/gpu:test_switched_edge_source`
