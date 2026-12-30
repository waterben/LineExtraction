//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file finite_math_eval.cpp
/// @brief Run time of loops GCC vectorizes only with finite math.
///
/// Usage: finite_math_eval
///
/// Times, on one thread, lsfm::Polar on 1024 x 1024 random gradients, which calls atan2,
/// sin and cos on every pixel, and the line graph matcher on 1000 random segments, which
/// takes the largest value over the segments around each one. It prints the fastest of the
/// runs. Build the program once with --config=release and once with
/// '--per_file_copt=^//.*@-ffinite-math-only' added, and compare. tools/scripts/find_finite_math_loops.sh
/// lists the loops that differ.

#include <geometry/line.hpp>
#include <imgproc/polar.hpp>
#include <lfd/LineGraphMatcher.hpp>
#include <lsd/line_graph.hpp>
#include <opencv2/core.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <limits>
#include <vector>

namespace {

constexpr int kSize = 1024;
constexpr int kRepeats = 50;
constexpr int kSegments = 1000;

/// @brief Segments of 10 to 100 pixels anywhere in the picture.
std::vector<lsfm::LineSegment<double>> randomSegments(cv::RNG& rng) {
  std::vector<lsfm::LineSegment<double>> segments;
  for (int i = 0; i != kSegments; ++i) {
    const cv::Point2d start(rng.uniform(0.0, 1.0 * kSize), rng.uniform(0.0, 1.0 * kSize));
    const double angle = rng.uniform(0.0, 2 * CV_PI), length = rng.uniform(10.0, 100.0);
    segments.emplace_back(lsfm::Vec2<double>(start.x, start.y),
                          lsfm::Vec2<double>(start.x + length * std::cos(angle), start.y + length * std::sin(angle)));
  }
  return segments;
}

template <class Run>
void report(const char* name, Run run, int repeats = kRepeats) {
  double best = std::numeric_limits<double>::max();
  for (int i = 0; i != repeats; ++i) {
    const auto start = std::chrono::steady_clock::now();
    run();
    best = std::min(best, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
  }
  std::printf("%-28s %7.2f ms\n", name, best);
}

}  // namespace

int main() {
  cv::setNumThreads(1);
  cv::RNG rng(1);
  cv::Mat dx(kSize, kSize, CV_32F), dy(kSize, kSize, CV_32F), phase, mag, x, y;
  rng.fill(dx, cv::RNG::UNIFORM, -255, 255);
  rng.fill(dy, cv::RNG::UNIFORM, -255, 255);

  using Polar = lsfm::Polar<float, float>;
  report("phase (atan2)", [&] { Polar::phase(dx, dy, phase); });
  report("cart2Polar (sqrt, atan2)", [&] { Polar::cart2Polar(dx, dy, mag, phase); });
  report("polar2Cart (cos, sin)", [&] { Polar::polar2Cart(mag, phase, x, y); });
  const auto segments_a = randomSegments(rng), segments_b = randomSegments(rng);
  const cv::Mat flat = cv::Mat::zeros(kSize, kSize, CV_16S);
  const lsfm::LineGraphBuilder<double> builder;
  const auto graph_a = builder.build(segments_a, flat, flat), graph_b = builder.build(segments_b, flat, flat);
  cv::Mat look_a(kSegments, 32, CV_32F), look_b(kSegments, 32, CV_32F);
  rng.fill(look_a, cv::RNG::UNIFORM, 0, 1);
  rng.fill(look_b, cv::RNG::UNIFORM, 0, 1);
  const lsfm::LineGraphMatcher<double> matcher;
  std::size_t matches = 0;
  report(
      "line graph match",
      [&] { matches = matcher.match(segments_a, graph_a, look_a, segments_b, graph_b, look_b).lines.size(); }, 10);

  // keeps the results in use
  std::printf("check: %.3f, %zu matches\n", cv::sum(x)[0] - cv::sum(dx)[0], matches);
  return 0;
}
