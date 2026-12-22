# Tasks

## 1. WP-001 Follow direction 0 on the device

Depends: none
Covers: Hysteresis on the device equals the CPU's

- [x] 1.1 Link an edge pixel of every direction into both maps
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::LinksAWeakEdgeToItsSeed`, which expects both maps to keep the same pixels -- fails today on a device, because the kernel leaves direction 0 out of the binary map; `LinksAWeakEdgeToItsSeedOnTheCpu` will pass on arrival, because the CPU function follows it already
  - Change: `libs/gpu/src/linking_kernel.cu`, `libs/gpu/src/linking_kernel.hpp`, `libs/gpu/tests/test_switched_edge_source.cpp`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_switched_edge_source`
- [x] 1.2 Hold the switched source to the CPU's results for a border of 0 and one that covers the image
  - Test: `libs/gpu/tests/test_switched_edge_source.cpp::ABorderTheDeviceCannotUseRunsOnTheCpu` -- will pass on arrival, because the CPU suppression bounds the border itself; taking the bound out of `FastNMS8::process` makes it fail
  - Change: `libs/gpu/tests/test_switched_edge_source.cpp`
  - Validate: `bazel test //libs/gpu:test_switched_edge_source`
  - Outcome: passed on arrival. Without the bound in the four functions of `FastNMS8`, `ABorderTheDeviceCannotUseRunsOnTheCpu` fails.
- [x] 1.3 Run the device cases on a GTX 1060, on Linux and on Windows
  - Test: none -- records the run of the cases 1.1 names on a device, which no CI job of this branch has
  - Change: `openspec/changes/gpu-linking-direction-zero/tasks.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --test_env=LSFM_REQUIRE_CUDA_DEVICE=1 //libs/gpu:test_switched_edge_source`
  - Outcome: 2026-12-22, GTX 1060, CUDA 12.6. Before the fix (63ab9ab, Linux) 9 cases of `test_switched_edge_source` fail, `LinksAWeakEdgeToItsSeed` among them, all because the binary maps differ. With it (afcf99e) all 36 pass on Linux and on Windows, and none skips.
