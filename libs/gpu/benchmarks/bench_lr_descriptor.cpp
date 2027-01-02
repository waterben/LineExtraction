//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file bench_lr_descriptor.cpp
/// @brief Google Benchmark of `SwitchedLrDescriptor` in mode cpu, cuda and auto.
///
/// Each row describes n lines of 20 to 180 pixels from `short` gradient images and a `uchar` image of 1920x1080 pixels
/// with the default spec, copies included. The label names the backend that ran, and the counter gives the lines
/// described per second. Run with: bazel run -c opt //libs/gpu:bench_lr_descriptor

#include <benchmark/benchmark.h>
#include <gpu/lr_descriptor.hpp>
#include <opencv2/core.hpp>

#include <cmath>
#include <string>
#include <vector>

namespace {

constexpr int kWidth = 1920;
constexpr int kHeight = 1080;

/// @brief A random gradient image in the range of a Sobel derivative of an 8-bit image.
cv::Mat gradient(cv::RNG& rng) {
  cv::Mat image(kHeight, kWidth, CV_16SC1);
  rng.fill(image, cv::RNG::UNIFORM, -1020, 1021);
  return image;
}

/// @brief Lines of 20 to 180 pixels in every direction, centered in the image.
std::vector<lsfm::LineSegment2f> random_lines(int count, cv::RNG& rng) {
  std::vector<lsfm::LineSegment2f> lines;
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

void BM_Describe(benchmark::State& state, lsfm::BackendMode mode) {
  lsfm::BackendPolicy policy;
  policy.mode = mode;
  // Without a device mode cuda runs on the CPU, which the cpu rows already time.
  if (mode == lsfm::BackendMode::kCuda && !lsfm::cuda_available(policy.device)) {
    state.SkipWithError("no usable CUDA device");
    return;
  }
  cv::RNG rng(42);
  const cv::Mat gx = gradient(rng);
  const cv::Mat gy = gradient(rng);
  cv::Mat img(kHeight, kWidth, CV_8UC1);
  rng.fill(img, cv::RNG::UNIFORM, 0, 256);
  const auto count = static_cast<int>(state.range(0));
  const std::vector<lsfm::LineSegment2f> lines = random_lines(count, rng);
  lsfm::SwitchedLrDescriptor lr(lsfm::LrSpec(), policy);
  lsfm::Backend expected = lsfm::Backend::kCpu;
  if (mode != lsfm::BackendMode::kCpu) {
    // The first call on a device allocates its buffers, and a device that fails shows before the timing.
    lr.describe(gx, gy, img, lines);
    expected = lr.backend();
    if (mode == lsfm::BackendMode::kCuda && expected != lsfm::Backend::kCuda) {
      state.SkipWithError(("the GPU path did not run: " + lr.choice().reason).c_str());
      return;
    }
  }

  // Google Benchmark's loop: `_` is the iteration, never read.
  for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
    benchmark::DoNotOptimize(lr.describe(gx, gy, img, lines).data);
    // A device that fails in between hands the call to the CPU, and the row would mix both.
    if (lr.backend() != expected) {
      state.SkipWithError(("the backend changed: " + lr.choice().reason).c_str());
      break;
    }
  }

  state.SetLabel(expected == lsfm::Backend::kCuda ? "cuda" : "cpu");
  state.counters["lines_per_second"] = benchmark::Counter(count, benchmark::Counter::kIsIterationInvariantRate);
}

/// @brief The sizes and the unit of every mode: wall time, since a device does its work outside this thread.
void describe_arguments(benchmark::internal::Benchmark* bench) {
  bench->Arg(1000)->Arg(4000)->Arg(10000)->Unit(benchmark::kMillisecond)->UseRealTime();
}

BENCHMARK_CAPTURE(BM_Describe, cpu, lsfm::BackendMode::kCpu)->Apply(describe_arguments);
BENCHMARK_CAPTURE(BM_Describe, cuda, lsfm::BackendMode::kCuda)->Apply(describe_arguments);
BENCHMARK_CAPTURE(BM_Describe, auto, lsfm::BackendMode::kAuto) -> Apply(describe_arguments);

}  // namespace
