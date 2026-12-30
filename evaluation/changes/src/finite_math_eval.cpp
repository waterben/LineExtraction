//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file finite_math_eval.cpp
/// @brief Run time of loops GCC vectorizes only with finite math.
///
/// Usage: finite_math_eval [--segments] [image...]
///
/// Times, on one thread, lsfm::Polar on 1024 x 1024 random gradients, which calls atan2,
/// sin and cos on every pixel, and the line graph matcher on 1000 random segments, which
/// takes the largest value over the segments around each one. With images it also times the
/// two phase congruency Laplacian detectors on them, which call atan2 on every pixel, and
/// counts their segments; with --segments it prints every segment instead of the times, to
/// compare two builds. It prints the fastest of the runs.
///
/// Build the program with --config=release, and compare with a second build that has
/// '--per_file_copt=^//.*@-DLSFM_NO_VECTOR_MATH' (the standard math calls) or
/// '--per_file_copt=^//.*@-ffinite-math-only' added. tools/scripts/find_finite_math_loops.sh
/// lists the loops GCC vectorizes only with finite math.

#include <geometry/line.hpp>
#include <imgproc/polar.hpp>
#include <lfd/LineGraphMatcher.hpp>
#include <lsd/line_graph.hpp>
#include <lsd/lsd_el_variants.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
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

std::vector<cv::Mat> readGray(const std::vector<std::string>& paths) {
  std::vector<cv::Mat> images;
  for (const auto& path : paths) {
    images.push_back(cv::imread(path, cv::IMREAD_GRAYSCALE));
    if (images.back().empty()) throw std::runtime_error("cannot read " + path);
  }
  return images;
}

/// @brief The time of one detector over all images and its segments, or the segments alone.
template <class Detector>
void detect(const char* name, const std::vector<cv::Mat>& images, bool print_segments) {
  Detector detector;
  std::size_t count = 0;
  const auto all = [&] {
    count = 0;
    for (const auto& image : images) {
      detector.detect(image);
      count += detector.lineSegments().size();
    }
  };
  if (!print_segments) {
    report(name, all, 5);
    std::printf("%-28s %7zu segments\n", name, count);
    return;
  }
  for (std::size_t i = 0; i != images.size(); ++i) {
    detector.detect(images[i]);
    for (const auto& segment : detector.lineSegments()) {
      const auto p = segment.startPoint(), q = segment.endPoint();
      std::printf("%s %zu %.3f %.3f %.3f %.3f\n", name, i, static_cast<double>(p.x()), static_cast<double>(p.y()),
                  static_cast<double>(q.x()), static_cast<double>(q.y()));
    }
  }
}

}  // namespace

int main(int argc, char** argv) try {
  cv::setNumThreads(1);
  const bool print_segments = argc > 1 && std::strcmp(argv[1], "--segments") == 0;
  const auto images = readGray({argv + (print_segments ? 2 : 1), argv + argc});
  using Variants = lsfm::ElVariants<double>;
  if (print_segments) {
    detect<Variants::Pclsq>("Pclsq", images, true);
    detect<Variants::Pclsqf>("Pclsqf", images, true);
    return 0;
  }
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
  if (!images.empty()) {
    detect<Variants::Pclsq>("LsdEL Pclsq", images, false);
    detect<Variants::Pclsqf>("LsdEL Pclsqf", images, false);
  }
  return 0;
} catch (const std::exception& error) {
  std::fprintf(stderr, "%s\n", error.what());
  return 1;
}
