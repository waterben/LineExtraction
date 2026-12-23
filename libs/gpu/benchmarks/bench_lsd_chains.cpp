//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file bench_lsd_chains.cpp
/// @brief Google Benchmark of `LsdChains` in mode cpu, cuda and auto, beside `LsdCC`.
///
/// Each row detects the line segments of a drawn image of the given width and height, copies included, with the default
/// settings, which both detectors share. The label names the backend that ran, and the counters give the pixels read
/// per second and the segments found.
/// Run with: bazel run -c opt //libs/gpu:bench_lsd_chains

#include <benchmark/benchmark.h>
#include <gpu/detail/stroke_image.hpp>
#include <gpu/lsd_chains.hpp>
#include <lsd/lsd_cc.hpp>
#include <opencv2/core.hpp>

#include <string>

namespace {

cv::Size size_of(const benchmark::State& state) {
  return {static_cast<int>(state.range(0)), static_cast<int>(state.range(1))};
}

void set_counters(benchmark::State& state, std::size_t segments) {
  state.counters["pixels_per_second"] =
      benchmark::Counter(size_of(state).area(), benchmark::Counter::kIsIterationInvariantRate);
  state.counters["segments"] = static_cast<double>(segments);
}

void BM_LsdChains(benchmark::State& state, lsfm::BackendMode mode) {
  lsfm::BackendPolicy policy;
  policy.mode = mode;
  // Without a device mode cuda runs on the CPU, which the cpu rows already time.
  if (mode == lsfm::BackendMode::kCuda && !lsfm::cuda_available(policy.device)) {
    state.SkipWithError("no usable CUDA device");
    return;
  }
  const cv::Mat image = lsfm::detail::stroke_image(size_of(state));
  lsfm::LsdChains<float> detector(policy);
  // The first image on a device allocates its buffers, and a device that fails shows before the timing.
  detector.detect(image);
  const lsfm::Backend expected = detector.backend();
  if (mode == lsfm::BackendMode::kCuda && expected != lsfm::Backend::kCuda) {
    state.SkipWithError(("the GPU path did not run: " + detector.choice().reason).c_str());
    return;
  }

  // Google Benchmark's loop: `_` is the iteration, never read.
  for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
    detector.detect(image);
    benchmark::DoNotOptimize(detector.lineSegments().data());
    // A device that fails in between hands the call to the CPU, and the row would mix both.
    if (detector.backend() != expected) {
      state.SkipWithError(("the backend changed: " + detector.choice().reason).c_str());
      break;
    }
  }

  state.SetLabel(expected == lsfm::Backend::kCuda ? "cuda" : "cpu");
  set_counters(state, detector.lineSegments().size());
}

void BM_LsdCC(benchmark::State& state) {
  const cv::Mat image = lsfm::detail::stroke_image(size_of(state));
  lsfm::LsdCC<float> detector;
  for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
    detector.detect(image);
    benchmark::DoNotOptimize(detector.lineSegments().data());
  }
  state.SetLabel("cpu");
  set_counters(state, detector.lineSegments().size());
}

/// @brief The sizes and the unit of every row: wall time, since a device does its work outside this thread.
void frame_arguments(benchmark::internal::Benchmark* bench) {
  bench->Args({640, 480})->Args({1920, 1080})->Args({3840, 2160})->Unit(benchmark::kMillisecond)->UseRealTime();
}

BENCHMARK(BM_LsdCC)->Apply(frame_arguments);
BENCHMARK_CAPTURE(BM_LsdChains, cpu, lsfm::BackendMode::kCpu)->Apply(frame_arguments);
BENCHMARK_CAPTURE(BM_LsdChains, cuda, lsfm::BackendMode::kCuda)->Apply(frame_arguments);
BENCHMARK_CAPTURE(BM_LsdChains, auto, lsfm::BackendMode::kAuto) -> Apply(frame_arguments);

}  // namespace
