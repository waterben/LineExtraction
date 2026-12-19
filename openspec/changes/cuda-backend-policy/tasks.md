# Tasks

## 1. WP-001 The package and the choice

Depends: none
Covers: A policy chooses the backend of one piece of work; The environment overrides the default policy; A build without CUDA runs the same API on the CPU
Touches: `libs/gpu/**`, `openspec/config.yaml`, `tools/cpp/coverage-floors.txt`, `README.md`

- [ ] 1.1 Choose CPU or CUDA for one piece of work from a policy
  - Test: `libs/gpu/tests/test_backend.cpp::ChooseBackend` -- fails today because `libs/gpu` does not exist
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/src/backend.cpp`, `libs/gpu/tests/test_backend.cpp`, `libs/gpu/README.md`, `README.md`, `openspec/config.yaml`, `tools/cpp/coverage-floors.txt`
  - Validate: `bazel test //libs/gpu:test_backend`, `python3 -m tools.ci.targets run lint-cpp`, `python3 -m tools.ci.targets run license-check`
- [ ] 1.2 Print the warning that CUDA was requested but is unavailable once, however many choices follow
  - Test: `libs/gpu/tests/test_once_warner.cpp::OnceWarner` and `libs/gpu/tests/test_backend.cpp::ChooseBackend.CudaWithoutDeviceWarnsOnce` -- fail today because there is no warner and `choose_backend` says nothing
  - Change: `libs/gpu/include/gpu/once_warner.hpp`, `libs/gpu/src/once_warner.cpp`, `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/src/backend.cpp`, `libs/gpu/tests/test_once_warner.cpp`, `libs/gpu/tests/test_backend.cpp`
  - Validate: `bazel test //libs/gpu:test_once_warner //libs/gpu:test_backend`
- [ ] 1.3 Read the policy from `LSFM_BACKEND`, `LSFM_MIN_PIXELS` and `LSFM_CUDA_DEVICE`
  - Test: `libs/gpu/tests/test_environment.cpp::BackendPolicyFromEnvironment` -- fails today because `BackendPolicy::from_environment` does not exist
  - Change: `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/src/backend.cpp`, `libs/gpu/tests/test_environment.cpp`
  - Validate: `bazel test //libs/gpu:test_environment //libs/gpu:test_backend`
- [ ] 1.4 Count the CUDA devices and name one, and report none in a build without CUDA
  - Test: `libs/gpu/tests/test_cuda_device.cpp::CudaDevice` -- fails today because `cuda_device_count` does not exist
  - Change: `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/src/cuda_device.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_cuda_device.cpp`
  - Validate: `bazel test //libs/gpu:test_cuda_device`, `bazel build --//tools/bazel/features:cuda=true //libs/gpu/...`

## 2. WP-002 The calibration

Depends: 1.1
Covers: A calibration replaces the default threshold; A calibration is stored as a file for its device
Touches: `libs/gpu/**`, `docs/BAZEL.md`

- [ ] 2.1 Find the crossover of a calibration's samples
  - Test: `libs/gpu/tests/test_calibration.cpp::Crossover` -- fails today because `calibration.hpp` does not exist
  - Change: `libs/gpu/include/gpu/calibration.hpp`, `libs/gpu/src/calibration.cpp`, `libs/gpu/tests/test_calibration.cpp`
  - Validate: `bazel test //libs/gpu:test_calibration`
- [ ] 2.2 Let a calibrated crossover decide the threshold of its operation in mode auto
  - Test: `libs/gpu/tests/test_backend.cpp::ChooseBackend.CalibrationOverridesMinPixels` -- fails today because `choose_backend` ignores a calibration
  - Change: `libs/gpu/src/backend.cpp`, `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/tests/test_backend.cpp`
  - Validate: `bazel test //libs/gpu:test_backend //libs/gpu:test_calibration`
- [ ] 2.3 Write a calibration to a JSON file and read it back without loss
  - Test: `libs/gpu/tests/test_calibration.cpp::CalibrationFile` -- fails today because a calibration has no file format
  - Change: `libs/gpu/include/gpu/calibration.hpp`, `libs/gpu/src/calibration.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_calibration.cpp`
  - Validate: `bazel test //libs/gpu:test_calibration`
- [ ] 2.4 Apply the calibration of `LSFM_CALIBRATION` or the per-user file only for the device it was measured on
  - Test: `libs/gpu/tests/test_calibration.cpp::ActiveCalibration` -- fails today because nothing loads a calibration by default
  - Change: `libs/gpu/include/gpu/calibration.hpp`, `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/src/calibration.cpp`, `libs/gpu/src/backend.cpp`, `libs/gpu/tests/test_calibration.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel build --//tools/bazel/features:cuda=true //libs/gpu/...`, `python3 -m tools.ci.targets run doc-check-cpp`

## 3. WP-003 The Python module

Depends: 2.4
Covers: The Python module exposes the switch
Touches: `libs/gpu/python/**`, `python/BUILD.bazel`, `tools/cpp/coverage-floors.txt`, `libs/gpu/README.md`

- [ ] 3.1 Expose the policy, the choice, the device count and the calibration as `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_cpu_mode_chooses_cpu` -- fails today because there is no `le_gpu` module
  - Change: `libs/gpu/python/BUILD.bazel`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `python/BUILD.bazel`, `tools/cpp/coverage-floors.txt`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run bindings-env`, `python3 -m tools.ci.targets run typecheck-py`
