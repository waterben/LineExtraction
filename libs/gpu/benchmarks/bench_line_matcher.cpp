//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file bench_line_matcher.cpp
/// @brief Google Benchmark of `SwitchedStereoLineMatcher` and `SwitchedMotionLineMatcher` in mode cpu, cuda and auto,
/// beside `StereoLineMatcher` and `MotionLineMatcher` of `lib_lfd`.
///
/// Each row matches n lines of 20 to 180 pixels with as many moved by a few pixels, in two images of 1920x1080 pixels
/// with `short` gradients, with the default settings and copies included; the
/// rows of `BM_StereoGiven` get the descriptors in place of the images. The label names the backend that ran; the
/// counters give the pairs tested per second and the matches.
/// Run with: bazel run -c opt //libs/gpu:bench_line_matcher

#include <benchmark/benchmark.h>
#include <gpu/line_matcher.hpp>
#include <lfd/MotionLineMatcher.hpp>
#include <lfd/StereoLineMatcher.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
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

/// @brief Two views of a noise image, the second moved by `kShift` pixels to the left, and their lines.
struct Views {
  lsfm::LineImages images[2]{};
  Lines lines[2]{};
};

constexpr int kShift = 8;

Views views_of(int count) {
  cv::RNG rng(42);
  cv::Mat scene(kHeight, kWidth + kShift, CV_8UC1);
  rng.fill(scene, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(scene, scene, cv::Size(5, 5), 0);
  Views views;
  for (int side = 0; side != 2; ++side) {
    lsfm::LineImages& images = views.images[side];
    images.img = scene(cv::Rect(side * kShift, 0, kWidth, kHeight)).clone();
    cv::Sobel(images.img, images.gx, CV_16S, 1, 0);
    cv::Sobel(images.img, images.gy, CV_16S, 0, 1);
  }
  views.lines[0] = random_lines(count, rng);
  for (const lsfm::LineSegment2f& line : views.lines[0]) {
    const lsfm::Vec2f a = line.startPoint();
    const lsfm::Vec2f b = line.endPoint();
    const auto shift = static_cast<float>(kShift);
    views.lines[1].emplace_back(lsfm::Vec4f(getX(a) - shift, getY(a), getX(b) - shift, getY(b)));
  }
  return views;
}

void count_pairs(benchmark::State& state, std::size_t matches) {
  const auto count = static_cast<double>(state.range(0));
  state.counters["pairs_per_second"] = benchmark::Counter(count * count, benchmark::Counter::kIsIterationInvariantRate);
  state.counters["matches"] = static_cast<double>(matches);
}

/// @brief Time `run` on a matcher: a function that matches the lines of two views and returns the matches.
template <class Matcher, class Run>
void time_matcher(benchmark::State& state, Matcher& matcher, lsfm::BackendMode mode, const Run& run) {
  const Views views = views_of(static_cast<int>(state.range(0)));
  // The first call on a device allocates its buffers, and a device that fails shows before the timing.
  const std::size_t matches = run(matcher, views).size();
  const lsfm::Backend expected = matcher.backend();
  if (mode == lsfm::BackendMode::kCuda && expected != lsfm::Backend::kCuda) {
    state.SkipWithError(("the GPU path did not run: " + matcher.choice().reason).c_str());
    return;
  }

  // Google Benchmark's loop: `_` is the iteration, never read.
  for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
    benchmark::DoNotOptimize(run(matcher, views).data());
    // A device that fails in between hands the call to the CPU, and the row would mix both.
    if (matcher.backend() != expected) {
      state.SkipWithError(("the backend changed: " + matcher.choice().reason).c_str());
      break;
    }
  }

  state.SetLabel(expected == lsfm::Backend::kCuda ? "cuda" : "cpu");
  count_pairs(state, matches);
}

lsfm::BackendPolicy policy_of(lsfm::BackendMode mode) {
  lsfm::BackendPolicy policy;
  policy.mode = mode;
  return policy;
}

lsfm::Vec2f movement() { return {static_cast<float>(kShift), 0.0F}; }

void BM_Stereo(benchmark::State& state, lsfm::BackendMode mode) {
  lsfm::StereoMatcherSpec spec;
  spec.filter.height = kHeight;
  lsfm::SwitchedStereoLineMatcher matcher(spec, policy_of(mode));
  time_matcher(state, matcher, mode, [](auto& m, const Views& views) -> const lsfm::LineMatches& {
    return m.match(views.images[0], views.lines[0], views.images[1], views.lines[1]);
  });
}

void BM_StereoGiven(benchmark::State& state, lsfm::BackendMode mode) {
  lsfm::StereoMatcherSpec spec;
  spec.filter.height = kHeight;
  lsfm::SwitchedStereoLineMatcher matcher(spec, policy_of(mode));
  const Views views = views_of(static_cast<int>(state.range(0)));
  cv::Mat descriptors[2];
  for (int side = 0; side != 2; ++side) {
    const lsfm::LineImages& images = views.images[side];
    lsfm::SwitchedLrDescriptor lr(spec.descriptor, policy_of(lsfm::BackendMode::kCpu));
    descriptors[side] = lr.describe(images.gx, images.gy, images.img, views.lines[side]);
  }
  time_matcher(state, matcher, mode, [&](auto& m, const Views& v) -> const lsfm::LineMatches& {
    return m.match_descriptors(descriptors[0], v.lines[0], descriptors[1], v.lines[1]);
  });
}

void BM_Motion(benchmark::State& state, lsfm::BackendMode mode) {
  lsfm::MotionMatcherSpec spec;
  spec.filter.width = kWidth;
  spec.filter.height = kHeight;
  lsfm::SwitchedMotionLineMatcher matcher(spec, policy_of(mode));
  time_matcher(state, matcher, mode, [](auto& m, const Views& views) -> const lsfm::LineMatches& {
    return m.match(views.images[0], views.lines[0], views.images[1], views.lines[1], movement());
  });
}

using Creator = lsfm::FdcGenericLR<float, lsfm::LineSegment2f, lsfm::GchGradImgInterpolate<float>>;

Creator creator_of(const lsfm::LineImages& images) {
  return Creator({{"gx", images.gx}, {"gy", images.gy}, {"img", images.img}});
}

/// @brief Time `run`, a function that matches the lines of two views with a matcher of `lib_lfd`.
template <class Run>
void time_reference(benchmark::State& state, const Views& views, const Run& run) {
  std::size_t matches = 0;
  for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
    lsfm::LineMatches found;
    run(views, found);
    matches = found.size();
    benchmark::DoNotOptimize(found.data());
  }
  count_pairs(state, matches);
}

void BM_StereoLineMatcher(benchmark::State& state) {
  const Views views = views_of(static_cast<int>(state.range(0)));
  Creator left = creator_of(views.images[0]);
  Creator right = creator_of(views.images[1]);
  lsfm::StereoLineMatcher<float> matcher(left, right, kHeight);
  time_reference(state, views,
                 [&](const Views& v, lsfm::LineMatches& found) { matcher.match(v.lines[0], v.lines[1], found); });
}

void BM_MotionLineMatcher(benchmark::State& state) {
  const Views views = views_of(static_cast<int>(state.range(0)));
  Creator current = creator_of(views.images[0]);
  Creator previous = creator_of(views.images[1]);
  lsfm::MotionLineMatcher<float> matcher(current, previous, kWidth, kHeight);
  time_reference(state, views, [&](const Views& v, lsfm::LineMatches& found) {
    matcher.match(v.lines[0], v.lines[1], std::make_pair(getX(movement()), getY(movement())), found);
  });
}

/// @brief The sizes and the unit of every row: wall time, since a device does its work outside this thread.
void matcher_arguments(benchmark::internal::Benchmark* bench) {
  bench->Arg(100)->Arg(300)->Arg(1000)->Arg(4000)->Arg(10000)->Unit(benchmark::kMillisecond)->UseRealTime();
}

BENCHMARK(BM_StereoLineMatcher)->Apply(matcher_arguments);
BENCHMARK_CAPTURE(BM_Stereo, cpu, lsfm::BackendMode::kCpu)->Apply(matcher_arguments);
BENCHMARK_CAPTURE(BM_Stereo, cuda, lsfm::BackendMode::kCuda)->Apply(matcher_arguments);
BENCHMARK_CAPTURE(BM_Stereo, auto, lsfm::BackendMode::kAuto) -> Apply(matcher_arguments);
BENCHMARK_CAPTURE(BM_StereoGiven, cpu, lsfm::BackendMode::kCpu)->Apply(matcher_arguments);
BENCHMARK_CAPTURE(BM_StereoGiven, cuda, lsfm::BackendMode::kCuda)->Apply(matcher_arguments);
BENCHMARK(BM_MotionLineMatcher)->Apply(matcher_arguments);
BENCHMARK_CAPTURE(BM_Motion, cpu, lsfm::BackendMode::kCpu)->Apply(matcher_arguments);
BENCHMARK_CAPTURE(BM_Motion, cuda, lsfm::BackendMode::kCuda)->Apply(matcher_arguments);
BENCHMARK_CAPTURE(BM_Motion, auto, lsfm::BackendMode::kAuto) -> Apply(matcher_arguments);

}  // namespace
