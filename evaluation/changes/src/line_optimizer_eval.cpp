/// @file line_optimizer_eval.cpp
/// @brief Time and accuracy of the line optimizer for every solver it can be built with.
///
/// The image is a Gaussian ridge of 1 px along a known segment, 200 x 200 px, as a gradient magnitude along an
/// edge looks. Each start is the segment shifted across by up to 0.8 px and turned by up to 0.8 degrees, and
/// the optimizer moves it back with its default stop rule. The error of a result is the mean distance of its
/// two end points to the true line.
///
///     line_optimizer_eval [starts]

#include <geometry/line_optimizer.hpp>
#include <imgproc/mean.hpp>
#include <opencv2/core.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <vector>

namespace {

using lsfm::LineSegment;
using lsfm::Vec2;
using Segment = LineSegment<double>;

constexpr double kDegree = std::numbers::pi / 180;

cv::Mat ridge(const Segment& line) {
  cv::Mat img(200, 200, CV_32F);
  for (int y = 0; y < img.rows; ++y) {
    for (int x = 0; x < img.cols; ++x) {
      const double d = line.distance(static_cast<double>(x), static_cast<double>(y));
      img.at<float>(y, x) = static_cast<float>(100 * std::exp(-d * d / 2));
    }
  }
  return img;
}

}  // namespace

int main(int argc, char** argv) {
  const int count = argc > 1 ? std::atoi(argv[1]) : 2000;
  cv::setNumThreads(1);
  const Segment truth(Vec2<double>(40.0, 60.0), Vec2<double>(160.0, 110.0));
  const cv::Mat mag = ridge(truth);

  std::vector<Segment> starts;
  cv::RNG rng(1);
  for (int i = 0; i != count; ++i) {
    Segment s = truth;
    s.translateOrtho(rng.uniform(-0.8, 0.8));
    s.rotate(rng.uniform(-0.8, 0.8) * kDegree, s.center());
    starts.push_back(s);
  }

  struct Solver {
    const char* name;
    lsfm::LineOptimizerBackend backend;
    lsfm::LineOptimizerMethod method;
  };
  using Backend = lsfm::LineOptimizerBackend;
  using Method = lsfm::LineOptimizerMethod;
  const Solver solvers[] = {
      {"LBFGS++ L-BFGS-B (default)", Backend::LBFGSPP, Method::LBFGS},
      {"cppoptlib BFGS", Backend::CPPOPTLIB, Method::BFGS},
      {"cppoptlib L-BFGS-B", Backend::CPPOPTLIB, Method::LBFGS},
      {"cppoptlib CG", Backend::CPPOPTLIB, Method::CG},
  };

  std::printf("| Solver | Time per line | Mean end-point error |\n| --- | ---: | ---: |\n");
  for (const Solver& solver : solvers) {
    lsfm::LineOptimizerOptions options;
    options.backend = solver.backend;
    options.method = solver.method;
    std::vector<Segment> lines = starts;
    const auto begin = std::chrono::steady_clock::now();
    for (Segment& line : lines) {
      lsfm::LineOptimizer<float>::optimize_line(
          mag, line, -1.0, 1.0, -kDegree, kDegree, 1.0, 1e-7,
          lsfm::Mean<double, float, lsfm::LinearInterpolator<double, float>>::process, options);
    }
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count();
    double error = 0;
    for (const Segment& line : lines)
      error += (std::abs(truth.distance(line.startPoint())) + std::abs(truth.distance(line.endPoint()))) / 2;
    std::printf("| %s | %.0f µs | %.3f px |\n", solver.name, us / count, error / count);
  }
  return 0;
}
