/// @file line_optimizer_dlib.cpp
/// @brief Time and accuracy of the line optimizer while it used dlib, on the scene of line_optimizer_eval.
///
/// It builds only against a commit from before dlib was replaced, so no target of this checkout names it.
/// docs/results/line-optimizer.md gives the command that runs it.
///
///     line_optimizer_eval [starts]

#include "line_optimizer_scene.hpp"
#include <geometry/line_optimizer.hpp>
#include <imgproc/mean.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {

template <class Search>
void run(
    const char* name, const Search& search, const lsfm::LineSegment<double>& truth, const cv::Mat& mag, int count) {
  std::vector<lsfm::LineSegment<double>> lines = ridge_starts(truth, count);
  const auto begin = std::chrono::steady_clock::now();
  for (auto& line : lines) {
    lsfm::LineOptimizer<float, Search>::optimize_line(
        mag, line, -1.0, 1.0, -kDegree, kDegree, 1.0, 1e-7,
        lsfm::Mean<double, float, lsfm::LinearInterpolator<double, float>>::process, search,
        dlib::objective_delta_stop_strategy(1e-7));
  }
  const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count();
  std::printf("| %s | %.0f µs | %.3f px |\n", name, us / count, mean_error(truth, lines));
}

}  // namespace

int main(int argc, char** argv) {
  const int count = argc > 1 ? std::atoi(argv[1]) : 2000;
  cv::setNumThreads(1);
  const lsfm::LineSegment<double> truth = ridge_line();
  const cv::Mat mag = ridge(truth);

  std::printf("| Solver | Time per line | Mean end-point error |\n| --- | ---: | ---: |\n");
  run("dlib BFGS (default)", dlib::bfgs_search_strategy(), truth, mag, count);
  run("dlib L-BFGS", dlib::lbfgs_search_strategy(10), truth, mag, count);
  run("dlib CG", dlib::cg_search_strategy(), truth, mag, count);
  return 0;
}
