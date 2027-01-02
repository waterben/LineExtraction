//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file bench_matcher.cpp
/// @brief Google Benchmark of `SwitchedMatcher` in mode cpu, cuda and auto.
///
/// Each row matches n query against n candidate descriptors of 72 values (an LBD descriptor) with k = 2, copies
/// included. The label names the backend that ran, and the counter gives the descriptor pairs compared per second.
/// Run with: bazel run -c opt //libs/gpu:bench_matcher

#include <benchmark/benchmark.h>
#include <gpu/matcher.hpp>
#include <opencv2/core.hpp>

#include <cstdint>
#include <string>

namespace {

constexpr int kDescriptorSize = 72;
constexpr int kNeighbors = 2;

/// @brief Random descriptors of unit length, one per row.
cv::Mat unit_descriptors(int count, cv::RNG& rng) {
  cv::Mat descriptors(count, kDescriptorSize, CV_32FC1);
  rng.fill(descriptors, cv::RNG::UNIFORM, -1.0, 1.0);
  for (int row = 0; row != count; ++row) {
    cv::Mat descriptor = descriptors.row(row);
    cv::normalize(descriptor, descriptor);
  }
  return descriptors;
}

void BM_Match(benchmark::State& state, lsfm::BackendMode mode) {
  lsfm::BackendPolicy policy;
  policy.mode = mode;
  // Without a device mode cuda runs on the CPU, which the cpu rows already time.
  if (mode == lsfm::BackendMode::kCuda && !lsfm::cuda_available(policy.device)) {
    state.SkipWithError("no usable CUDA device");
    return;
  }
  const int count = static_cast<int>(state.range(0));
  cv::RNG rng(42);
  const cv::Mat queries = unit_descriptors(count, rng);
  const cv::Mat candidates = unit_descriptors(count, rng);
  lsfm::MatcherSpec spec;
  spec.k = kNeighbors;
  lsfm::SwitchedMatcher matcher(spec, policy);
  lsfm::Backend expected = lsfm::Backend::kCpu;
  if (mode != lsfm::BackendMode::kCpu) {
    // The first call on a device allocates its buffers, and a device that fails shows before the timing.
    matcher.match(queries, candidates);
    expected = matcher.backend();
    if (mode == lsfm::BackendMode::kCuda && expected != lsfm::Backend::kCuda) {
      state.SkipWithError(("the GPU path did not run: " + matcher.choice().reason).c_str());
      return;
    }
  }

  // Google Benchmark's loop: `_` is the iteration, never read.
  for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
    benchmark::DoNotOptimize(matcher.match(queries, candidates).distances.data());
    // A device that fails in between hands the call to the CPU, and the row would mix both.
    if (matcher.backend() != expected) {
      state.SkipWithError(("the backend changed: " + matcher.choice().reason).c_str());
      break;
    }
  }

  state.SetLabel(expected == lsfm::Backend::kCuda ? "cuda" : "cpu");
  const auto pairs = static_cast<std::int64_t>(count) * count;
  state.counters["pairs_per_second"] =
      benchmark::Counter(static_cast<double>(pairs), benchmark::Counter::kIsIterationInvariantRate);
}

/// @brief The sizes and the unit of every mode: wall time, since a device does its work outside this thread.
void match_arguments(benchmark::internal::Benchmark* bench) {
  bench->Arg(1000)->Arg(4000)->Arg(10000)->Unit(benchmark::kMillisecond)->UseRealTime();
}

BENCHMARK_CAPTURE(BM_Match, cpu, lsfm::BackendMode::kCpu)->Apply(match_arguments);
BENCHMARK_CAPTURE(BM_Match, cuda, lsfm::BackendMode::kCuda)->Apply(match_arguments);
BENCHMARK_CAPTURE(BM_Match, auto, lsfm::BackendMode::kAuto) -> Apply(match_arguments);

}  // namespace
