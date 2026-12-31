/// @file line_optimizer_eval.cpp
/// @brief Time and accuracy of the line optimizer for every solver it can be built with.
///
/// The scene is that of line_optimizer_scene.hpp. The optimizer moves each start back to the ridge with its
/// default stop rule.
///
///     line_optimizer_eval [starts]

#include "line_optimizer_scene.hpp"
#include <geometry/line_optimizer.hpp>
#include <imgproc/mean.hpp>
#include <opencv2/core.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

using lsfm::LineSegment;
using Segment = LineSegment<double>;

int main(int argc, char** argv) {
  const int count = argc > 1 ? std::atoi(argv[1]) : 2000;
  cv::setNumThreads(1);
  const Segment truth = ridge_line();
  const cv::Mat mag = ridge(truth);
  const std::vector<Segment> starts = ridge_starts(truth, count);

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
    std::printf("| %s | %.0f µs | %.3f px |\n", solver.name, us / count, mean_error(truth, lines));
  }
  return 0;
}
