//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file bench_line_graph.cpp
/// @brief Google Benchmark tests of building a line graph and of matching two.
///
/// The arguments are the number of segments per image and, for the matching, the number of threads.
/// Run with: bazel run -c opt //libs/lfd:bench_line_graph

#include <benchmark/benchmark.h>
#include <geometry/line.hpp>
#include <geometry/point.hpp>
#include <lfd/LineGraphMatcher.hpp>
#include <lsd/line_graph.hpp>
#include <opencv2/core.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <random>
#include <vector>

namespace {

/// Segments, their graph and an appearance row for each.
struct Image {
  std::vector<lsfm::LineSegment<float>> segments{};
  lsfm::LineGraph<float> graph{};
  cv::Mat rows{};
};

/// Two images with the same segments in the same order, a few pixels apart, as a photo of 800 x 600 pixels has them.
/// The directions gather around the horizontal and the vertical, as on buildings.
std::vector<Image> imagePair(std::size_t count) {
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> x(0, 800), y(0, 600), length(15, 80), shift(-3, 3);
  std::normal_distribution<float> tilt(0, 0.1F), value(0, 1);
  std::uniform_int_distribution<int> quarter(0, 3);
  constexpr int kColumns = 72;
  std::vector<Image> ret(2);
  for (Image& image : ret) image.rows.create(static_cast<int>(count), kColumns, CV_32F);
  for (int i = 0; i != static_cast<int>(count); ++i) {
    const float angle = static_cast<float>(quarter(rng)) * std::numbers::pi_v<float> / 2 + tilt(rng);
    const float size = length(rng), from_x = x(rng), from_y = y(rng);
    const float to_x = from_x + size * std::cos(angle), to_y = from_y + size * std::sin(angle);
    for (int c = 0; c != kColumns; ++c) ret[0].rows.at<float>(i, c) = value(rng);
    for (int c = 0; c != kColumns; ++c) ret[1].rows.at<float>(i, c) = ret[0].rows.at<float>(i, c) + value(rng);
    for (Image& image : ret) {
      const lsfm::Vec2<float> from(from_x + shift(rng), from_y + shift(rng));
      const lsfm::Vec2<float> to(to_x + shift(rng), to_y + shift(rng));
      image.segments.emplace_back(from, to);
      cv::normalize(image.rows.row(i), image.rows.row(i));
    }
  }
  for (Image& image : ret) image.graph = lsfm::LineGraph<float>({}, std::vector<lsfm::LineEdge<float>>(count), {});
  return ret;
}

/// Builds the graph of one image's segments. The junctions are tested against gradients of noise, which most of
/// them fail.
void BM_LineGraphBuild(benchmark::State& state) {
  const std::vector<Image> images = imagePair(static_cast<std::size_t>(state.range(0)));
  cv::Mat gx(600, 800, CV_32F), gy(600, 800, CV_32F);
  cv::RNG rng(7);
  rng.fill(gx, cv::RNG::NORMAL, 0, 1);
  rng.fill(gy, cv::RNG::NORMAL, 0, 1);
  const lsfm::LineGraphBuilder<float> builder;
  for (auto _ : state)  // NOLINT(clang-analyzer-deadcode.DeadStores)
    benchmark::DoNotOptimize(builder.build(images[0].segments, gx, gy));
}

/// Matches two images, all of the work included.
void BM_LineGraphMatch(benchmark::State& state) {
  const std::vector<Image> images = imagePair(static_cast<std::size_t>(state.range(0)));
  const Image &a = images[0], &b = images[1];
  cv::setNumThreads(static_cast<int>(state.range(1)));
  const lsfm::LineGraphMatcher<float> matcher;
  for (auto _ : state)  // NOLINT(clang-analyzer-deadcode.DeadStores)
    benchmark::DoNotOptimize(matcher.match(a.segments, a.graph, a.rows, b.segments, b.graph, b.rows));
}

/// Prepares one image, which happens once however many images it is matched to.
void BM_LineGraphPrepare(benchmark::State& state) {
  const std::vector<Image> images = imagePair(static_cast<std::size_t>(state.range(0)));
  const Image& a = images[0];
  cv::setNumThreads(static_cast<int>(state.range(1)));
  const lsfm::LineGraphMatcher<float> matcher;
  for (auto _ : state)  // NOLINT(clang-analyzer-deadcode.DeadStores)
    benchmark::DoNotOptimize(matcher.prepare(a.segments, a.graph, a.rows));
}

/// Matches two images that were prepared before.
void BM_LineGraphMatchPrepared(benchmark::State& state) {
  const std::vector<Image> images = imagePair(static_cast<std::size_t>(state.range(0)));
  const Image &a = images[0], &b = images[1];
  cv::setNumThreads(static_cast<int>(state.range(1)));
  const lsfm::LineGraphMatcher<float> matcher;
  const auto first = matcher.prepare(a.segments, a.graph, a.rows);
  const auto second = matcher.prepare(b.segments, b.graph, b.rows);
  for (auto _ : state)  // NOLINT(clang-analyzer-deadcode.DeadStores)
    benchmark::DoNotOptimize(matcher.match(first, second));
}

/// Matches two prepared images with 1000 points both show, the first end points of their segments among them.
void BM_LineGraphMatchPoints(benchmark::State& state) {
  const std::vector<Image> images = imagePair(static_cast<std::size_t>(state.range(0)));
  const Image &a = images[0], &b = images[1];
  cv::setNumThreads(static_cast<int>(state.range(1)));
  const lsfm::LineGraphMatcher<float> matcher;
  const auto first = matcher.prepare(a.segments, a.graph, a.rows);
  const auto second = matcher.prepare(b.segments, b.graph, b.rows);
  lsfm::LineGraphMatcher<float>::PointMatchVector points;
  for (std::size_t i = 0; points.size() != 1000; i = (i + 1) % a.segments.size())
    points.emplace_back(a.segments[i].startPoint(), b.segments[i].startPoint());
  for (auto _ : state)  // NOLINT(clang-analyzer-deadcode.DeadStores)
    benchmark::DoNotOptimize(matcher.match(first, second, points));
}

/// The numbers of segments and threads of all benchmarks.
void sizes(benchmark::internal::Benchmark* benchmark) {
  benchmark->ArgNames({"segments", "threads"})->ArgsProduct({{100, 750, 1500}, {1, 4}});
  // The work is done by OpenCV's threads, which the time of the calling thread leaves out.
  benchmark->Unit(benchmark::kMillisecond)->UseRealTime();
}

BENCHMARK(BM_LineGraphBuild)->ArgName("segments")->Arg(750)->Arg(1500)->Arg(6000)->Unit(benchmark::kMillisecond);
BENCHMARK(BM_LineGraphMatch)->Apply(sizes);
BENCHMARK(BM_LineGraphPrepare)->Apply(sizes);
BENCHMARK(BM_LineGraphMatchPrepared)->Apply(sizes);
BENCHMARK(BM_LineGraphMatchPoints)->Apply(sizes);

}  // namespace
