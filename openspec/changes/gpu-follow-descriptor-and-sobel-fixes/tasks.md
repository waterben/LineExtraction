# Tasks

## 1. WP-001 Follow the CPU classes in the GPU code

Depends: none
Covers: The device results equal the CPU results; Zero crossings of a Laplacian on the device equal the CPU's; What the device cannot do as the CPU does stays there; What the device cannot do as the CPU does for a Laplacian stays there; The CPU path gives the pairs of the CPU filters; The switched gradient follows the backend policy

- [x] 1.1 Filter motion pairs by their distance and by directions modulo a full turn
  - Test: `libs/gpu/tests/test_line_pairs.cpp::TheMotionTestKeepsThePairsOfMotionLineFilter`, `TheMotionTestComparesDirectionsAcrossZeroDegrees`, `libs/gpu/tests/test_switched_line_filter.cpp::AMotionPairIsKeptAcrossZeroDegrees`, `AMotionPairNeedsOneNearEnd`, `MotionDeviceMatchesCpu`, `libs/gpu/python/tests/test_le_gpu.py::test_switched_motion_line_filter_takes_a_largest_distance` -- fails today because the filter has no distance and its test of a pair steps from 360 to 0 degrees
  - Change: `libs/gpu/include/gpu/line_filter.hpp`, `libs/gpu/include/gpu/detail/line_pairs.hpp`, `libs/gpu/src/line_pairs.cpp`, `libs/gpu/src/line_filter.cpp`, `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/tests/test_line_pairs.cpp`, `libs/gpu/tests/test_switched_line_filter.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/README.md`, `libs/gpu/python/README.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_line_pairs //libs/gpu:test_switched_line_filter //libs/gpu/python:test_le_gpu`
- [x] 1.2 Leave a Sobel whose responses can lie halfway between two whole numbers on the CPU
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::WhatTheDeviceCannotDoEquallyStaysOnTheCpu`, `TakesFractionsThatNoResponseBringsNearTheMiddle`, `EqualsTheCpuSourceOnTheDiagonalsOfAScaledSobel`, `libs/gpu/tests/test_switched_gradient.cpp::ASobelTheBackendsCouldRoundDifferentlyStaysOnTheCpu`, `AResponseThatIsNotExactInFloatStaysOnTheCpu` -- fails today because a Sobel of 9 taps or more, and in `SwitchedGradient` a response above 2^24, run on the device
  - Change: `libs/gpu/src/device_support.cpp`, `libs/gpu/src/device_support.hpp`, `libs/gpu/src/device_derivatives.hpp`, `libs/gpu/src/edge_stage.cpp`, `libs/gpu/src/gradient.cpp`, `libs/gpu/include/gpu/gradient.hpp`, `libs/gpu/include/gpu/edge_source.hpp`, `libs/gpu/tests/test_switched_edge_source.cpp`, `libs/gpu/tests/test_switched_gradient.cpp`, `libs/gpu/README.md`, `libs/imgproc/include/imgproc/derivative.hpp`, `evaluation/performance/README.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_switched_edge_source //libs/gpu:test_switched_gradient`
- [x] 1.3 Search the zero crossings and the pixels of a row as the CPU does
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::FindsZeroCrossingsNextToZeros`, `SettlesZeroCrossingsThatDependOnEachOther`, `libs/gpu/tests/test_switched_lr_descriptor.cpp` -- the first two fail today on a device because a response that touches zero counts as a crossing and a large step wraps
  - Change: `libs/gpu/src/crossing_kernel.cu`, `libs/gpu/src/lr_kernel.cu`, `libs/gpu/tests/test_switched_edge_source.cpp`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_switched_edge_source //libs/gpu:test_switched_lr_descriptor`
- [ ] 1.4 Run the device cases on a GTX 1060, on Linux and on Windows
  - Test: none -- records the run of the device cases 1.1 to 1.3 name, which no CI job of this branch has
  - Change: `openspec/changes/gpu-follow-descriptor-and-sobel-fixes/tasks.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --test_env=LSFM_REQUIRE_CUDA_DEVICE=1 //libs/gpu:all`
