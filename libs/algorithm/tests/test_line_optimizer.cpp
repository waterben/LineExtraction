//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line_optimizer.cpp
/// @brief Ground-truth tests for LineOptimizer and PrecisionOptimize.
///
/// Each test renders a synthetic gradient magnitude image: a Gaussian ridge
/// centered on a known line segment. The optimizer starts from a shifted and
/// rotated copy of that segment and must move it back onto the ridge. The
/// checks compare against the known line, not against any solver's exact
/// output, so they hold for any correct box-constrained optimizer.
///
/// The test target builds with LSFM_LINE_OPTIMIZER_CPPOPTLIB, so it covers
/// both solver backends: the LineOptimizer suite runs LBFGS++ and each
/// cppoptlib method, and PrecisionOptimize runs cppoptlib, where its
/// search_strategy selects BFGS, L-BFGS-B or CG.

#include <algorithm/precision_optimize.hpp>
#include <geometry/line_optimizer.hpp>
#include <imgproc/mean.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <tuple>

namespace {

using lsfm::LineSegment;
using lsfm::Vec2;
using Segment = LineSegment<double>;

constexpr double kDegToRad = CV_PI / 180.0;
constexpr int kRows = 200;
constexpr int kCols = 200;
constexpr double kSigma = 1.0;      // Ridge width in pixels.
constexpr double kAmplitude = 100;  // Ridge height; int images round it.

/// @brief The line every test tries to recover.
Segment truth_segment() { return Segment(Vec2<double>(40.0, 60.0), Vec2<double>(160.0, 110.0)); }

/// @brief Start segment: the truth moved by @p shift pixels and rotated by @p rot_deg degrees.
Segment perturbed(const Segment& truth, double shift, double rot_deg) {
  Segment s = truth;
  s.translateOrtho(shift);
  s.rotate(rot_deg * kDegToRad, s.center());
  return s;
}

/// @brief Render a Gaussian ridge along @p line into a CV_32F or CV_32S image.
/// @param line Line the ridge is centered on.
/// @param type CV_32F or CV_32S.
/// @param noise_sigma Standard deviation of added Gaussian noise (0 for none).
/// @param sigma Ridge width in pixels.
cv::Mat ridge_image(const Segment& line, int type, double noise_sigma = 0.0, double sigma = kSigma) {
  cv::Mat img(kRows, kCols, CV_64F);
  for (int y = 0; y < kRows; ++y) {
    for (int x = 0; x < kCols; ++x) {
      const double dist = line.distance(static_cast<double>(x), static_cast<double>(y));
      img.at<double>(y, x) = kAmplitude * std::exp(-dist * dist / (2.0 * sigma * sigma));
    }
  }
  if (noise_sigma > 0) {
    cv::Mat noise(kRows, kCols, CV_64F);
    cv::RNG rng(42);
    rng.fill(noise, cv::RNG::NORMAL, 0.0, noise_sigma);
    img += noise;
    cv::max(img, 0.0, img);
  }
  cv::Mat out;
  img.convertTo(out, type);
  return out;
}

/// @brief Largest distance of @p seg's end points from the infinite line through @p truth.
double max_endpoint_distance(const Segment& seg, const Segment& truth) {
  return std::max(std::abs(truth.distance(seg.startPoint())), std::abs(truth.distance(seg.endPoint())));
}

/// @brief Angle between two segments in degrees, folded into [0, 90].
double angle_difference_deg(const Segment& a, const Segment& b) {
  double diff = std::abs(a.angle() - b.angle()) / kDegToRad;
  diff = std::fmod(diff, 180.0);
  return std::min(diff, 180.0 - diff);
}

// Tolerances: on a clean ridge the optimum is the truth itself, so the result
// is limited by the stop criterion and the interpolation. Measured with the
// LBFGS++ L-BFGS-B solver, every case ends within 0.001 px and 0.0001 degree,
// clean or noisy, float or int; with cppoptlib's BFGS, L-BFGS-B and CG within
// 0.0015 px and 0.0013 degree. The bounds below leave room for another
// solver while still separating a recovered line from the start, which is
// 0.4 px and 0.3 degree off.
constexpr double kCleanPx = 0.05;
constexpr double kCleanDeg = 0.05;
constexpr double kNoisyPx = 0.15;
constexpr double kNoisyDeg = 0.15;

}  // namespace

/// @brief A solver backend and method for the LineOptimizer suite.
using SolverCase = std::tuple<lsfm::LineOptimizerBackend, lsfm::LineOptimizerMethod>;

/// @brief Options that select @p solver, with the default stop settings.
lsfm::LineOptimizerOptions solver_options(const SolverCase& solver) {
  lsfm::LineOptimizerOptions opts;
  opts.backend = std::get<0>(solver);
  opts.method = std::get<1>(solver);
  return opts;
}

// LineOptimizer called directly, with the default stop settings.
class LineOptimizerTest : public ::testing::TestWithParam<SolverCase> {};

TEST_P(LineOptimizerTest, RecoversShiftedAndRotatedSegmentFloat) {
  const Segment truth = truth_segment();
  const cv::Mat mag = ridge_image(truth, CV_32F);
  Segment seg = perturbed(truth, -0.4, 0.3);
  ASSERT_GT(max_endpoint_distance(seg, truth), 0.3);

  using Opt = lsfm::LineOptimizer<float>;
  const double value = Opt::optimize_line(mag, seg, -1.0, 1.0, -kDegToRad, kDegToRad, 1.0, 1e-7,
                                          lsfm::Mean<double, float, lsfm::LinearInterpolator<double, float>>::process,
                                          solver_options(GetParam()));

  EXPECT_LT(max_endpoint_distance(seg, truth), kCleanPx);
  EXPECT_LT(angle_difference_deg(seg, truth), kCleanDeg);
  // The optimizer maximizes the mean magnitude, so it ends near the ridge height (linear interpolation of a
  // one-pixel-wide ridge reads about 7 percent below the peak).
  EXPECT_GT(value, 0.9 * kAmplitude);
}

TEST_P(LineOptimizerTest, ReturnsShiftAndRotationThatUndoThePerturbation) {
  const Segment truth = truth_segment();
  const cv::Mat mag = ridge_image(truth, CV_32F);
  const Segment start = perturbed(truth, 0.5, 0.0);

  using Opt = lsfm::LineOptimizer<float>;
  double d = 0;
  double r = 0;
  Opt::optimize(mag, start, d, r, -1.0, 1.0, -kDegToRad, kDegToRad, 1.0, 1e-7,
                lsfm::Mean<double, float, lsfm::LinearInterpolator<double, float>>::process,
                solver_options(GetParam()));

  EXPECT_NEAR(d, -0.5, kCleanPx);
  EXPECT_NEAR(r / kDegToRad, 0.0, kCleanDeg);
}

// The ridge sits outside the box: the result must stop on the bound.
TEST_P(LineOptimizerTest, StopsOnTheDistanceBound) {
  const Segment truth = truth_segment();
  const cv::Mat mag = ridge_image(truth, CV_32F);
  const Segment start = perturbed(truth, -1.5, 0.0);

  using Opt = lsfm::LineOptimizer<float>;
  double d = 0;
  double r = 0;
  Opt::optimize(mag, start, d, r, -1.0, 1.0, -kDegToRad, kDegToRad, 1.0, 1e-7,
                lsfm::Mean<double, float, lsfm::LinearInterpolator<double, float>>::process,
                solver_options(GetParam()));

  EXPECT_NEAR(d, 1.0, 1e-3);
  EXPECT_NEAR(r / kDegToRad, 0.0, kCleanDeg);
}

// The start sits on a bound of a one-sided interval and the optimum lies inside:
// a sine-transformed solver must still step inward from the bound.
TEST_P(LineOptimizerTest, LeavesAStartOnTheDistanceBound) {
  const Segment truth = truth_segment();
  const cv::Mat mag = ridge_image(truth, CV_32F);
  const Segment start = perturbed(truth, -0.3, 0.0);

  using Opt = lsfm::LineOptimizer<float>;
  double d = 0;  // On the lower bound of [0, 1].
  double r = 0;
  Opt::optimize(mag, start, d, r, 0.0, 1.0, -kDegToRad, kDegToRad, 1.0, 1e-7,
                lsfm::Mean<double, float, lsfm::LinearInterpolator<double, float>>::process,
                solver_options(GetParam()));

  EXPECT_NEAR(d, 0.3, kCleanPx);
  EXPECT_NEAR(r / kDegToRad, 0.0, kCleanDeg);
}

TEST_P(LineOptimizerTest, LeavesAStartOnTheRotationBound) {
  const Segment truth = truth_segment();
  const cv::Mat mag = ridge_image(truth, CV_32F);
  const Segment start = perturbed(truth, 0.0, -0.3);

  using Opt = lsfm::LineOptimizer<float>;
  double d = 0;
  double r = 0;  // On the lower bound of [0, 1 degree].
  Opt::optimize(mag, start, d, r, -1.0, 1.0, 0.0, kDegToRad, 1.0, 1e-7,
                lsfm::Mean<double, float, lsfm::LinearInterpolator<double, float>>::process,
                solver_options(GetParam()));

  EXPECT_NEAR(d, 0.0, kCleanPx);
  EXPECT_NEAR(r / kDegToRad, 0.3, kCleanDeg);
}

// The ridge has compact support and the start sits on it, on the bound of a wide one-sided interval: a
// solver that relocates its start must not lose the start, even where the relocated one sees a flat zero.
TEST_P(LineOptimizerTest, KeepsAStartOnABoundWhereTheRelocatedStartIsFlat) {
  const Segment truth = truth_segment();
  cv::Mat mag(kRows, kCols, CV_32F, cv::Scalar(0));
  for (int y = 0; y < kRows; ++y) {
    for (int x = 0; x < kCols; ++x) {
      if (std::abs(truth.distance(static_cast<double>(x), static_cast<double>(y))) < 1.5) mag.at<float>(y, x) = 100.f;
    }
  }

  using Opt = lsfm::LineOptimizer<float>;
  double d = 0;
  double r = 0;
  const double value = Opt::optimize(mag, truth, d, r, 0.0, 100.0, -kDegToRad, kDegToRad, 1.0, 1e-7,
                                     lsfm::Mean<double, float, lsfm::LinearInterpolator<double, float>>::process,
                                     solver_options(GetParam()));

  EXPECT_GT(value, 0.95 * kAmplitude);
  EXPECT_LT(d, 1.5);
}

// The start sits inside an asymmetric interval, 0.9 of the half width from the center, and the ridge is narrow:
// a solver must search from the start it was given. A start moved toward the center would land far from the
// ridge, on a flat zero, and never find it.
TEST_P(LineOptimizerTest, KeepsAnInteriorStartOnAnAsymmetricInterval) {
  const Segment truth = truth_segment();
  const cv::Mat mag = ridge_image(truth, CV_32F, 0.0, 0.8);
  const Segment start = perturbed(truth, -1.3, 0.0);

  using Opt = lsfm::LineOptimizer<float>;
  double d = 0.5;  // Interval [-1, 29]: the scaled start is -0.9, and a start moved to -0.5 would be d = 6.5.
  double r = 0;
  const double value = Opt::optimize(mag, start, d, r, -1.0, 29.0, -kDegToRad, kDegToRad, 1.0, 1e-7,
                                     lsfm::Mean<double, float, lsfm::LinearInterpolator<double, float>>::process,
                                     solver_options(GetParam()));

  // A ridge this narrow is sampled coarsely, so the tolerances are the noisy ones; the start itself reads 61.
  EXPECT_NEAR(d, 1.3, kNoisyPx);
  EXPECT_NEAR(r / kDegToRad, 0.0, kNoisyDeg);
  EXPECT_GT(value, 0.85 * kAmplitude);
}

// Close to a bound but not on it: the gradient factor is small there, and the optimum lies inside.
TEST_P(LineOptimizerTest, LeavesAStartNearTheDistanceBound) {
  const Segment truth = truth_segment();
  const cv::Mat mag = ridge_image(truth, CV_32F);
  const Segment start = perturbed(truth, -0.3, 0.0);

  using Opt = lsfm::LineOptimizer<float>;
  double d = 0.005;  // Scaled start -0.99 on [0, 1].
  double r = 0;
  Opt::optimize(mag, start, d, r, 0.0, 1.0, -kDegToRad, kDegToRad, 1.0, 1e-7,
                lsfm::Mean<double, float, lsfm::LinearInterpolator<double, float>>::process,
                solver_options(GetParam()));

  EXPECT_NEAR(d, 0.3, kCleanPx);
  EXPECT_NEAR(r / kDegToRad, 0.0, kCleanDeg);
}

/// @brief Readable test name, such as CppoptlibBFGS.
std::string solver_case_name(const ::testing::TestParamInfo<SolverCase>& info) {
  static const char* const kMethod[] = {"BFGS", "LBFGS", "CG"};
  const bool cppoptlib = std::get<0>(info.param) == lsfm::LineOptimizerBackend::CPPOPTLIB;
  return std::string(cppoptlib ? "Cppoptlib" : "Lbfgspp") + kMethod[static_cast<int>(std::get<1>(info.param))];
}

INSTANTIATE_TEST_SUITE_P(
    AllSolvers,
    LineOptimizerTest,
    ::testing::Values(SolverCase{lsfm::LineOptimizerBackend::LBFGSPP, lsfm::LineOptimizerMethod::LBFGS},
                      SolverCase{lsfm::LineOptimizerBackend::CPPOPTLIB, lsfm::LineOptimizerMethod::BFGS},
                      SolverCase{lsfm::LineOptimizerBackend::CPPOPTLIB, lsfm::LineOptimizerMethod::LBFGS},
                      SolverCase{lsfm::LineOptimizerBackend::CPPOPTLIB, lsfm::LineOptimizerMethod::CG}),
    solver_case_name);

/// @brief Parameters: search strategy, stop strategy, magnitude type, noise.
using PrecisionCase = std::tuple<int, int, int, bool>;

class PrecisionOptimizeTest : public ::testing::TestWithParam<PrecisionCase> {};

TEST_P(PrecisionOptimizeTest, RecoversSegment) {
  const auto [search, stop, type, noisy] = GetParam();
  const Segment truth = truth_segment();
  const cv::Mat mag = ridge_image(truth, type, noisy ? 0.05 * kAmplitude : 0.0);
  Segment seg = perturbed(truth, -0.4, 0.3);

  lsfm::PrecisionOptimize opt;
  opt.value("search_strategy", search);
  opt.value("stop_strategy", stop);
  if (stop == static_cast<int>(lsfm::PrecisionStopStrategy::GRAD_NORM)) {
    // A finite-difference gradient of an interpolated image never reaches
    // the default 1e-7, so the gradient-norm stop gets a reachable
    // threshold and an iteration cap.
    opt.value("stop_delta", 1e-3);
    opt.value("max_iterations", 200);
  }
  opt.optimize_line(mag, seg);

  const double px_tol = noisy || type != CV_32F ? kNoisyPx : kCleanPx;
  const double deg_tol = noisy || type != CV_32F ? kNoisyDeg : kCleanDeg;
  EXPECT_LT(max_endpoint_distance(seg, truth), px_tol);
  EXPECT_LT(angle_difference_deg(seg, truth), deg_tol);
}

TEST(PrecisionOptimizeParametersTest, ReportsAnUnknownName) {
  lsfm::PrecisionOptimize opt;
  opt.value("search_range_d", 2.0);
  EXPECT_EQ(opt.value("search_range_d").getDouble(), 2.0);
  EXPECT_THROW(opt.value("search_range", 3.0), std::invalid_argument);
  EXPECT_THROW(opt.value(lsfm::ValueManager::NameValueVector{{"search_range", 3.0}}), std::invalid_argument);
  EXPECT_THROW(lsfm::PrecisionOptimize({{"use_fats", true}}), std::invalid_argument);
  EXPECT_EQ(opt.value("search_range_d").getDouble(), 2.0);
}

TEST(PrecisionOptimizeResultTest, ReturnsThePositiveMeanMagnitude) {
  const Segment truth = truth_segment();
  const cv::Mat mag = ridge_image(truth, CV_32F, 0.0);
  std::vector<Segment> lines{perturbed(truth, -0.4, 0.3)};
  const std::vector<double> means = lsfm::PrecisionOptimize().optimize_all(mag, lines);
  ASSERT_EQ(means.size(), 1U);
  EXPECT_GT(means[0], 0.9 * kAmplitude);
  EXPECT_LE(means[0], kAmplitude);
}

/// @brief Readable test name, such as BFGSDeltaFloatClean.
std::string precision_case_name(const ::testing::TestParamInfo<PrecisionCase>& info) {
  static const char* const kSearch[] = {"BFGS", "LBFGS", "CG"};
  static const char* const kStop[] = {"Delta", "GradNorm"};
  return std::string(kSearch[std::get<0>(info.param)]) + kStop[std::get<1>(info.param)] +
         (std::get<2>(info.param) == CV_32F ? "Float" : "Int") + (std::get<3>(info.param) ? "Noisy" : "Clean");
}

INSTANTIATE_TEST_SUITE_P(AllStrategies,
                         PrecisionOptimizeTest,
                         ::testing::Combine(::testing::Values(0, 1, 2),  // BFGS, LBFGS, CG
                                            ::testing::Values(0, 1),     // objective delta, gradient norm
                                            ::testing::Values(CV_32F, CV_32S),
                                            ::testing::Bool()),
                         precision_case_name);

TEST(LineOptimizerBuildTest, HasTheCppoptlibBackend) { EXPECT_TRUE(lsfm::kLineOptimizerHasCppoptlib); }
