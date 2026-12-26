//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file bench_pairwise_line_matcher.cpp
/// @brief Google Benchmark tests of the pairwise line matcher and the rotation filter.
///
/// The argument of the matcher is the number of candidates, the one of the filter the number of lines per image.
/// Run with: bazel run -c opt //libs/lfd:bench_pairwise_line_matcher

#include <benchmark/benchmark.h>
#include <geometry/line.hpp>
#include <lfd/GlobalRotationFilter.hpp>
#include <lfd/PairwiseLineMatcher.hpp>

#include <cmath>
#include <cstddef>
#include <numbers>
#include <random>
#include <vector>

namespace {

/// A descriptor of one number.
struct Tag {
  float value{0};

  float distance(const Tag& rhs) const { return std::abs(value - rhs.value); }
};

/// Two images with the same lines in the same order, the second one turned by 20 degrees with a little noise. The
/// directions gather around the horizontal and the vertical, as on buildings.
struct Pair {
  std::vector<lsfm::LineSegment<float>> left{}, right{};
};

Pair imagePair(std::size_t count) {
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> x(0, 1200), y(0, 900), length(20, 120);
  std::normal_distribution<float> tilt(0, 0.15F), noise(0, 0.7F);
  std::uniform_int_distribution<int> quarter(0, 3);
  const float c = std::cos(0.35F), s = std::sin(0.35F);
  Pair ret;
  for (std::size_t i = 0; i != count; ++i) {
    const float angle = static_cast<float>(quarter(rng)) * std::numbers::pi_v<float> / 2 + tilt(rng);
    const float size = length(rng), from_x = x(rng), from_y = y(rng);
    const float to_x = from_x + size * std::cos(angle), to_y = from_y + size * std::sin(angle);
    ret.left.emplace_back(lsfm::Vec2<float>(from_x, from_y), lsfm::Vec2<float>(to_x, to_y));
    const lsfm::Vec2<float> from(c * from_x - s * from_y + 300 + noise(rng), s * from_x + c * from_y + noise(rng));
    const lsfm::Vec2<float> to(c * to_x - s * to_y + 300 + noise(rng), s * to_x + c * to_y + noise(rng));
    ret.right.emplace_back(from, to);
  }
  return ret;
}

/// Matches two images with two candidates per line, the right one and a random one.
void BM_PairwiseLineMatcher(benchmark::State& state) {
  const std::size_t lines = static_cast<std::size_t>(state.range(0)) / 2;
  const Pair images = imagePair(lines);
  std::mt19937 rng(11);
  std::uniform_real_distribution<float> distance(0.05F, 0.3F);
  std::uniform_int_distribution<int> any(0, static_cast<int>(lines) - 1);
  std::vector<lsfm::DescriptorMatch<float>> candidates;
  for (int i = 0; i != static_cast<int>(lines); ++i) {
    candidates.emplace_back(i, i, distance(rng));
    candidates.emplace_back(i, any(rng), distance(rng));
  }
  const std::vector<Tag> tags(lines);
  const lsfm::PairwiseLineMatcher<float, Tag> matcher;
  std::vector<lsfm::DescriptorMatch<float>> matches;
  for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
    matcher.match1D(images.left, images.right, tags, tags, candidates, matches);
    benchmark::DoNotOptimize(matches);
  }
}

/// Creates the pairs that the rotation filter keeps, of all pairs of lines.
void BM_GlobalRotationFilter(benchmark::State& state) {
  const std::size_t lines = static_cast<std::size_t>(state.range(0));
  const Pair images = imagePair(lines);
  lsfm::GlobalRotationFilter<float, std::vector<lsfm::LineSegment<float>>> filter;
  filter.train(images.left, images.right);
  std::vector<lsfm::FeatureMatch<float>> matches;
  for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
    filter.create(lines, lines, matches);
    benchmark::DoNotOptimize(matches);
  }
}

}  // namespace

BENCHMARK(BM_PairwiseLineMatcher)->Arg(250)->Arg(1000)->Arg(4000)->Unit(benchmark::kMillisecond);
BENCHMARK(BM_GlobalRotationFilter)->Arg(1000)->Unit(benchmark::kMillisecond);

BENCHMARK_MAIN();
