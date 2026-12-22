# Tasks

## 1. WP-001 Take the Rayleigh noise estimate

Depends: none
Covers: The switched frequency operators ask the backend policy; The noise threshold of phase congruency is the CPU operators'; The GPU results agree with the CPU results; The switched frequency operators are available from Python

- [x] 1.1 Accept noise method -2 and compute its threshold as the CPU operators do
  - Test: `libs/gpu/tests/test_frequency.cpp::PhaseCongruencyCpuPath`, `TheFilterBankReproducesTheCpuResults`, `ABlackImageHasNoPhaseCongruency`, `ABlackImageHasNoPhaseCongruencyOnADevice` and `PhaseCongruencyDeviceMatchesCpu` with noise method -2 -- fails today because the constructor throws for it
  - Change: `libs/gpu/src/frequency.cpp`, `libs/gpu/include/gpu/frequency.hpp`, `libs/gpu/include/gpu/detail/frequency_bank.hpp`, `libs/gpu/tests/test_frequency.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu:test_frequency`
- [x] 1.2 Take `noise_method=-2` from Python
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_phase_congruency_takes_the_rayleigh_noise` -- fails today because the constructor raises for it
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`
  - Validate: `bazel test //libs/gpu/python:test_le_gpu`
- [x] 1.3 Count a histogram without comparing every value with every bin
  - Test: `libs/utility/tests/test_matlab_helpers.cpp::PutsAValueInTheBinWhoseEdgesHoldIt` -- will pass on arrival, because the counts must not change; leaving out either step to the neighboring bins makes it fail
  - Change: `libs/utility/include/utility/matlab_helpers.hpp`, `libs/utility/tests/test_matlab_helpers.cpp`
  - Validate: `bazel test //libs/utility:test_matlab_helpers //libs/imgproc:test_quadrature_pc`
  - Outcome: passed on arrival by design. Leaving out the step down or the step up makes `PutsAValueInTheBinWhoseEdgesHoldIt` fail. In a copy of the loop, 1920x1080 values took 8 ms instead of 120 ms on one core, with the same counts.

## 2. WP-002 Drop what worked around the CPU defects

Depends: WP-001
Covers: The GPU results agree with the CPU results

- [x] 2.1 Hold pc_sqf to the bounds for two odd DFT sides and build no bank ahead
  - Test: `libs/gpu/tests/test_frequency.cpp::TheFilterBankReproducesTheCpuResults`, `PhaseCongruencyCpuPath` and `PhaseCongruencyDeviceMatchesCpu` for `pc_sqf` on an image with two odd DFT sides -- will pass on arrival, because the CPU filter is defined there since its fix; returning NaN from `QuadratureSF::docpf` at the zero frequency makes them fail
  - Change: `libs/gpu/src/frequency.cpp`, `libs/gpu/tests/test_frequency.cpp`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu:test_frequency //libs/gpu:test_calibrate`
  - Outcome: passed on arrival. With the guard for the zero frequency taken out of `QuadratureSF::docpf`, `PhaseCongruencyCpuPath` and `TheFilterBankReproducesTheCpuResults` fail. The device case is run by 2.3.
- [x] 2.2 Time PCSqf on every image in the GPU frequency benchmark
  - Test: none -- the benchmark's tasks have no test; its baseline is compared for two odd DFT sides by `evaluation/performance/tests/test_parallel_frequency.cpp`, which gains that size
  - Change: `evaluation/performance/src/gpuFrequency.cpp`, `evaluation/performance/tests/test_parallel_frequency.cpp`, `evaluation/performance/README.md`
  - Validate: `bazel test //evaluation/performance:test_parallel_frequency`
- [x] 2.3 Run the device cases on a GTX 1060, on Linux and on Windows
  - Test: none -- records the run of the cases 1.1 and 2.1 name on a device, which no CI job of this branch has
  - Change: `openspec/changes/cuda-rayleigh-noise/tasks.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --test_env=LSFM_REQUIRE_CUDA_DEVICE=1 //libs/gpu:test_frequency`
  - Outcome: 2026-12-22 at accebb6, GTX 1060, CUDA 12.6, Linux and Windows: 26 of 26 cases of `test_frequency` pass on both and none skips. With noise method -2 the phase congruency differs by at most 6.0e-5, for `pc_sqf` with two odd DFT sides included.
