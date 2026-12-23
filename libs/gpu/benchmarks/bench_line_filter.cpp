//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file bench_line_filter.cpp
/// @brief Google Benchmark of `SwitchedStereoLineFilter` and `SwitchedMotionLineFilter` in mode cpu, cuda and auto.
///
/// Each row filters n lines of 20 to 180 pixels against as many others in an image of 1920x1080 pixels with the default
/// settings, copies included. The label names the backend that ran; the counters give the pairs tested per second and
/// the pairs kept. Run with: bazel run -c opt //libs/gpu:bench_line_filter

#include <benchmark/benchmark.h>
#include <gpu/line_filter.hpp>
#include <opencv2/core.hpp>

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace {

constexpr int kWidth = 1920;
constexpr int kHeight = 1080;

using Lines = std::vector<lsfm::LineSegment2f>;

/// @brief Lines of 20 to 180 pixels in every direction, centered in the image.
Lines random_lines(int count, cv::RNG& rng) {
  Lines lines;
  for (int i = 0; i != count; ++i) {
    const float x = rng.uniform(0.0F, static_cast<float>(kWidth));
    const float y = rng.uniform(0.0F, static_cast<float>(kHeight));
    const float half = rng.uniform(10.0F, 90.0F);
    const float angle = rng.uniform(0.0F, static_cast<float>(2.0 * CV_PI));
    const float dx = half * std::cos(angle);
    const float dy = half * std::sin(angle);
    lines.emplace_back(lsfm::Vec4f(x - dx, y - dy, x + dx, y + dy));
  }
  return lines;
}

/// @brief Time `run` on a filter: a function that filters two sets of lines and returns the pairs.
template <class Filter, class Run>
void time_filter(benchmark::State& state, Filter& filter, lsfm::BackendMode mode, const Run& run) {
  cv::RNG rng(42);
  const auto count = static_cast<int>(state.range(0));
  const Lines first = random_lines(count, rng);
  const Lines second = random_lines(count, rng);
  // The first call on a device allocates its buffers, and a device that fails shows before the timing.
  const std::size_t kept = run(filter, first, second).size();
  const lsfm::Backend expected = filter.backend();
  if (mode == lsfm::BackendMode::kCuda && expected != lsfm::Backend::kCuda) {
    state.SkipWithError(("the GPU path did not run: " + filter.choice().reason).c_str());
    return;
  }

  // Google Benchmark's loop: `_` is the iteration, never read.
  for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
    benchmark::DoNotOptimize(run(filter, first, second).data());
    // A device that fails in between hands the call to the CPU, and the row would mix both.
    if (filter.backend() != expected) {
      state.SkipWithError(("the backend changed: " + filter.choice().reason).c_str());
      break;
    }
  }

  state.SetLabel(expected == lsfm::Backend::kCuda ? "cuda" : "cpu");
  state.counters["pairs_per_second"] =
      benchmark::Counter(static_cast<double>(count) * count, benchmark::Counter::kIsIterationInvariantRate);
  state.counters["kept"] = static_cast<double>(kept);
}

lsfm::BackendPolicy policy_of(lsfm::BackendMode mode) {
  lsfm::BackendPolicy policy;
  policy.mode = mode;
  return policy;
}

void BM_Stereo(benchmark::State& state, lsfm::BackendMode mode) {
  lsfm::StereoFilterSpec spec;
  spec.height = kHeight;
  lsfm::SwitchedStereoLineFilter filter(spec, policy_of(mode));
  time_filter(state, filter, mode, [](auto& f, const Lines& left, const Lines& right) -> const lsfm::LinePairs& {
    return f.candidates(left, right);
  });
}

void BM_Motion(benchmark::State& state, lsfm::BackendMode mode) {
  lsfm::MotionFilterSpec spec;
  spec.width = kWidth;
  spec.height = kHeight;
  lsfm::SwitchedMotionLineFilter filter(spec, policy_of(mode));
  time_filter(state, filter, mode, [](auto& f, const Lines& current, const Lines& previous) -> const lsfm::LinePairs& {
    return f.candidates(current, previous, lsfm::Vec2f(0.0F, 0.0F));
  });
}

/// @brief The sizes and the unit of every mode: wall time, since a device does its work outside this thread.
void filter_arguments(benchmark::internal::Benchmark* bench) {
  bench->Arg(300)->Arg(1000)->Arg(2000)->Arg(4000)->Arg(10000)->Unit(benchmark::kMillisecond)->UseRealTime();
}

BENCHMARK_CAPTURE(BM_Stereo, cpu, lsfm::BackendMode::kCpu)->Apply(filter_arguments);
BENCHMARK_CAPTURE(BM_Stereo, cuda, lsfm::BackendMode::kCuda)->Apply(filter_arguments);
BENCHMARK_CAPTURE(BM_Stereo, auto, lsfm::BackendMode::kAuto) -> Apply(filter_arguments);
BENCHMARK_CAPTURE(BM_Motion, cpu, lsfm::BackendMode::kCpu)->Apply(filter_arguments);
BENCHMARK_CAPTURE(BM_Motion, cuda, lsfm::BackendMode::kCuda)->Apply(filter_arguments);
BENCHMARK_CAPTURE(BM_Motion, auto, lsfm::BackendMode::kAuto) -> Apply(filter_arguments);

}  // namespace
