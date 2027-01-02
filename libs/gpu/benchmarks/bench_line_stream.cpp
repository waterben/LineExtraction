//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file bench_line_stream.cpp
/// @brief Google Benchmark of `LineStream` beside `LsdChains`, in mode cpu and cuda.
///
/// `OneByOne` waits for each frame before it pushes the next one, so a row is the time from a frame to its segments;
/// `Full` keeps two frames in the stream, so a row is the time between two results. `Described` is `OneByOne` with the
/// LBD descriptors of the segments, 9 bands of 7 rows. `LsdChains` detects the same frames without a stream. The label
/// names the backend that ran. Run with: bazel run -c opt //libs/gpu:bench_line_stream

#include <benchmark/benchmark.h>
#include <gpu/line_stream.hpp>
#include <gpu/lsd_chains.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <cstddef>
#include <optional>
#include <vector>

namespace {

constexpr int kFrames = 8;
constexpr int kPixelsPerStroke = 4000;

/// @brief Frames of strokes of random gray under weak noise, each frame moved against the one before it.
std::vector<cv::Mat> moving_frames(const cv::Size& size) {
  constexpr int kStep = 6;
  const cv::Size whole(size.width + kFrames * kStep, size.height);
  cv::Mat scene(whole, CV_8UC1, cv::Scalar(128));
  cv::RNG rng(42);
  for (int i = 0; i != whole.area() / kPixelsPerStroke + 1; ++i) {
    const cv::Point start(rng.uniform(0, whole.width), rng.uniform(0, whole.height));
    const cv::Point step(rng.uniform(-120, 121), rng.uniform(-120, 121));
    cv::line(scene, start, start + step, cv::Scalar(rng.uniform(0, 256)), rng.uniform(1, 6), cv::LINE_8);
  }
  std::vector<cv::Mat> frames;
  for (int i = 0; i != kFrames; ++i) {
    cv::Mat noise(size, CV_8UC1);
    rng.fill(noise, cv::RNG::UNIFORM, 0, 9);
    frames.push_back(scene(cv::Rect(cv::Point(i * kStep, 0), size)) + noise);
  }
  return frames;
}

/// @brief The frames of a row, over and over.
class Camera {
 public:
  explicit Camera(const benchmark::State& state)
      : frames_(moving_frames(cv::Size(static_cast<int>(state.range(0)), static_cast<int>(state.range(1))))) {}

  const cv::Mat& next() { return frames_[index_++ % frames_.size()]; }

 private:
  std::vector<cv::Mat> frames_;
  std::size_t index_ = 0;
};

/// @brief The policy of a row, or a skipped row where it asks for a device the machine does not have.
bool set_mode(benchmark::State& state, lsfm::BackendMode mode, lsfm::BackendPolicy& policy) {
  policy.mode = mode;
  if (mode == lsfm::BackendMode::kCuda && !lsfm::cuda_available(policy.device)) {
    state.SkipWithError("no usable CUDA device");
    return false;
  }
  return true;
}

/// @brief Whether a frame ran on the backend of its row; one that did not fails the row, which would mix both.
bool ran_on(benchmark::State& state, lsfm::BackendMode mode, const lsfm::BackendChoice& choice) {
  if ((choice.backend == lsfm::Backend::kCuda) == (mode == lsfm::BackendMode::kCuda)) return true;
  state.SkipWithError(("the backend changed: " + choice.reason).c_str());
  return false;
}

void BM_LsdChains(benchmark::State& state, lsfm::BackendMode mode) {
  lsfm::BackendPolicy policy;
  if (!set_mode(state, mode, policy)) return;
  Camera camera(state);
  lsfm::LsdChains<float> detector(policy);
  detector.detect(camera.next());  // allocates the buffers
  // Google Benchmark's loop: `_` is the iteration, never read.
  for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
    detector.detect(camera.next());
    benchmark::DoNotOptimize(detector.lineSegments().data());
    if (!ran_on(state, mode, detector.choice())) break;
  }
  state.SetLabel(lsfm::to_string(mode));
}

void run_stream(benchmark::State& state,
                lsfm::BackendMode mode,
                int pending,
                const std::optional<lsfm::LbdSpec>& descriptors = std::nullopt) {
  lsfm::BackendPolicy policy;
  if (!set_mode(state, mode, policy)) return;
  Camera camera(state);
  lsfm::LineStreamSettings settings;
  settings.descriptors = descriptors;
  lsfm::LineStream<float> stream(settings, policy);
  for (int i = 0; i != settings.depth; ++i) benchmark::DoNotOptimize(stream.push(camera.next()));
  while (stream.pending() > pending) benchmark::DoNotOptimize(stream.pop());

  for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
    if (!stream.push(camera.next())) {
      state.SkipWithError("the stream is full");
      return;
    }
    const auto lines = stream.pop();
    if (!lines) break;  // one was pushed just now
    benchmark::DoNotOptimize(lines->segments.data());
    if (!ran_on(state, mode, lines->choice)) break;
    if (descriptors && !ran_on(state, mode, lines->descriptor_choice)) break;
  }
  state.SetLabel(lsfm::to_string(mode));
}

void BM_OneByOne(benchmark::State& state, lsfm::BackendMode mode) { run_stream(state, mode, 0); }

void BM_Full(benchmark::State& state, lsfm::BackendMode mode) { run_stream(state, mode, 1); }

void BM_Described(benchmark::State& state, lsfm::BackendMode mode) { run_stream(state, mode, 0, lsfm::LbdSpec{}); }

/// @brief The sizes and the unit of every row: wall time, since the work is done outside this thread.
void frame_arguments(benchmark::internal::Benchmark* bench) {
  bench->Args({1920, 1080})->Args({3840, 2160})->Unit(benchmark::kMillisecond)->UseRealTime();
}

BENCHMARK_CAPTURE(BM_LsdChains, cpu, lsfm::BackendMode::kCpu)->Apply(frame_arguments);
BENCHMARK_CAPTURE(BM_OneByOne, cpu, lsfm::BackendMode::kCpu)->Apply(frame_arguments);
BENCHMARK_CAPTURE(BM_Full, cpu, lsfm::BackendMode::kCpu)->Apply(frame_arguments);
BENCHMARK_CAPTURE(BM_Described, cpu, lsfm::BackendMode::kCpu)->Apply(frame_arguments);
BENCHMARK_CAPTURE(BM_LsdChains, cuda, lsfm::BackendMode::kCuda)->Apply(frame_arguments);
BENCHMARK_CAPTURE(BM_OneByOne, cuda, lsfm::BackendMode::kCuda)->Apply(frame_arguments);
BENCHMARK_CAPTURE(BM_Full, cuda, lsfm::BackendMode::kCuda)->Apply(frame_arguments);
BENCHMARK_CAPTURE(BM_Described, cuda, lsfm::BackendMode::kCuda)->Apply(frame_arguments);

}  // namespace
