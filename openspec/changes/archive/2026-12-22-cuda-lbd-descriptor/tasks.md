# Tasks

## 1. WP-001 The CPU path of the switched LBD descriptor

Depends: none
Covers: The switched LBD descriptor follows the backend policy; The CPU path is the CPU descriptor
Touches: `libs/gpu/**`, `libs/lfd/**`, `docs/internal/backlog.md`

- [x] 1.1 Compute descriptors on the CPU through `SwitchedLbd` and report the backend and the reason
  - Test: `libs/gpu/tests/test_switched_lbd.cpp::CpuPath` -- fails today because `gpu/lbd.hpp` does not exist
  - Change: `libs/lfd/BUILD.bazel`, `libs/lfd/README.md`, `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/lbd.hpp`, `libs/gpu/src/lbd.cpp`, `libs/gpu/tests/test_switched_lbd.cpp`, `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/include/gpu/calibration.hpp`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_switched_lbd`, `bazel build //libs/lfd/...`, `python3 -m tools.ci.targets run lint-cpp`, `python3 -m tools.ci.targets run license-check`
  - Outcome: 2026-12-22: red: `bazel test //libs/gpu:test_switched_lbd` failed to build, `gpu/lbd.hpp: No such file or directory`; green: the same command passes, 17 `CpuPath` cases (descriptors equal to `FdcLBD` value by value for `short` and `float` gradients, several bands and widths and regions of a larger image; the backend and reason in each mode; the threshold on the sampled pixels and the calibration of `lbd.9x7`; nothing to sample; refused specs, images and lines; a kept result unchanged), and also with `--//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6` on a machine without a GPU. `bazel build //libs/lfd/... //libs/gpu/...` builds; `lint-cpp`, `format-check-cpp`, `doc-check-cpp`, `lint-spell`, `license-check` and `core-build` (97 of 97 tests) pass through `python3 -m tools.ci.targets run <target>`; `.venv/bin/python -m tools.cpp.api_docs` passes, and `.venv/bin/python -m tools.cpp.clang_tidy --files libs/gpu/src/lbd.cpp libs/gpu/tests/test_switched_lbd.cpp` reports no finding. `bazel cquery 'somepath(//libs/gpu:lib_gpu, @arpackpp//...)'` is empty.

## 2. WP-002 The GPU path

Depends: WP-001
Covers: The GPU descriptors equal the CPU descriptors
Touches: `libs/gpu/**`, `libs/lfd/**`, `README.md`, `docs/**`

- [x] 2.1 Give the band weights and the step from band sums to descriptor a class of their own
  - Test: `libs/lfd/tests/test_lbd_bands.cpp::LbdBands` -- fails today because `lfd/detail/lbd_bands.hpp` does not exist
  - Change: `libs/lfd/include/lfd/detail/lbd_bands.hpp`, `libs/lfd/include/lfd/FeatureDescriptorLBD.hpp`, `libs/lfd/BUILD.bazel`, `libs/lfd/tests/test_lbd_bands.cpp`, `docs/LICENSES.md`
  - Validate: `bazel test //libs/lfd/... //libs/gpu:test_switched_lbd`
  - Outcome: 2026-12-22: red: `bazel test //libs/lfd:test_lbd_bands` failed to build, `lfd/detail/lbd_bands.hpp: No such file or directory`; green: `bazel test //libs/lfd/... //libs/gpu:test_switched_lbd` passes, 7 `LbdBands` cases. `FdcLBD` gives the same bytes before and after the move for 2000 random lines, some leaving the image, in `float` and `double` from `short` and floating-point gradients with 9x7, 5x3 and 1x4 bands, in fastbuild and with `-c opt` (one SHA-256 for all four files, no value of the first set not a number).
- [x] 2.2 Sum the bands on the device and return the CPU path's descriptors
  - Test: `libs/gpu/tests/test_switched_lbd.cpp::DeviceMatchesCpu` -- fails today because there is no CUDA path; skips without a device
  - Change: `libs/gpu/src/lbd_kernel.hpp`, `libs/gpu/src/lbd_kernel.cu`, `libs/gpu/src/device_block.cuh`, `libs/gpu/src/current_device.cuh`, `libs/gpu/src/compaction_kernel.cu`, `libs/gpu/src/lbd.cpp`, `libs/gpu/include/gpu/lbd.hpp`, `libs/gpu/tests/test_switched_lbd.cpp`, `libs/gpu/README.md`, `docs/LICENSES.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_lbd //libs/gpu:test_compaction`
  - Outcome: 2026-12-22: red: with the CUDA flags a call on device 1000 gave the reason `this build has no CUDA LBD descriptor`, not a device failure; the four cases that need a device skip here. green: `bazel test //libs/gpu/...` passes, and so does the second command: 21 cases compile, 17 pass and the 4 device cases skip on this machine without a GPU.
    2026-12-22: at 8e9bd77 on a GTX 1060 (Windows, CUDA 12.6) all 21 cases pass and none skips: `DeviceMatchesCpu` finds every value equal.
- [x] 2.3 Complete the comments and documents the verification found wanting
  - Test: none -- comments and prose; the comment check is its proof
  - Change: `libs/lfd/include/lfd/detail/lbd_bands.hpp`, `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/README.md`, `README.md`, `docs/BAZEL.md`, `docs/internal/backlog.md`
  - Validate: `.venv/bin/python -m tools.cpp.doc_comments libs/lfd/include/lfd/detail/lbd_bands.hpp`, `python3 -m tools.ci.targets run lint-spell`
  - Outcome: 2026-12-22: red: the first command reported 8 findings on `lbd_bands.hpp`; green: it reports none on the six changed public headers, and `lint-spell` passes.

## 3. WP-003 Calibration and benchmark

Depends: WP-002
Covers: The calibration command measures the LBD descriptor
Touches: `libs/gpu/**`, `docs/BAZEL.md`, `evaluation/performance/**`

- [x] 3.1 Time the LBD descriptor and write its crossover with `lsfm_gpu_calibrate`
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateLbd` -- fails today because the calibration has no descriptor operation
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/include/gpu/lbd.hpp`, `libs/gpu/src/lbd.cpp`, `libs/gpu/apps/gpu_calibrate.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/tests/test_switched_lbd.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu:test_calibrate`, `bazel build //libs/gpu:lsfm_gpu_calibrate`
  - Outcome: 2026-12-22: red: `bazel test //libs/gpu:test_calibrate` failed to build, `CalibrationHost` has no member named `time_lbd`; green: the same command passes, 40 cases, 7 of them `CalibrateLbd`, and the command builds. The count of sampled pixels became the public `lbd_sampled_pixels`, so the timer and the policy use one definition.
    2026-12-22: at 7e68889 on a GTX 1060 (CUDA 12.6), with a missing device a failure, all of `//libs/gpu:all`, `//evaluation/performance:test_cuda` and `//libs/lfd:test_lbd_bands` pass on Windows and Linux, `test_calibrate` with its 40 cases among them, and `//libs/gpu/python:test_le_gpu` on Linux.
- [x] 3.2 Add a Google Benchmark of the LBD descriptor in each mode
  - Test: none -- a benchmark row has no assertion; building and listing it is its check
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/benchmarks/bench_lbd.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel build //libs/gpu/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu/...`
  - Outcome: 2026-12-22: red: none, a benchmark row has no assertion; green: both commands pass. `bazel run -c opt //libs/gpu:bench_lbd` on a 4-core machine without a GPU lists the nine rows: the CPU takes 228, 910 and 2049 ms for 1000, 4000 and 10000 lines, and the `cuda` rows report `no usable CUDA device`.
- [x] 3.3 Record the measured times
  - Test: none -- measurements; the two commands are their source
  - Change: `evaluation/performance/README.md`, `evaluation/performance/calibration/oxygen-gtx1060-lbd.json`
  - Validate: `python3 -m tools.ci.targets run lint-spell`
  - Outcome: 2026-12-22: red: none, a record has no assertion; green: `bench_lbd` and `lsfm_gpu_calibrate --device 0 --repetitions 9` ran at 7e68889 with `-c opt` on a GTX 1060 (Linux, CUDA 12.6) with exit code 0; the file holds the `lbd.9x7` operation of that run, and `lint-spell` passes.

## 4. WP-004 Python

Depends: WP-001
Covers: The switched LBD descriptor is available from Python
Touches: `libs/gpu/python/**`, `docs/BAZEL.md`

- [x] 4.1 Expose `SwitchedLbd` in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_lbd_cpu_mode` -- fails today because `le_gpu` has no LBD descriptor
  - Change: `libs/gpu/python/BUILD.bazel`, `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
  - Outcome: 2026-12-22: red: `bazel test //libs/gpu/python/...` failed 8 cases with `module 'le_gpu' has no attribute 'SwitchedLbd'`; green: the same command passes, 74 cases, and so does `typecheck-py`. The descriptors equal `le_lfd.FdcLBD`'s value for value.
