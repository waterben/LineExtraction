//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann & Manuel Lange
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_optimizer.hpp
/// @brief Line segment optimization using gradient magnitude.
///
/// Provides LineOptimizer for refining line segment positions by maximizing
/// gradient magnitude response. Uses the box-constrained L-BFGS-B solver of
/// LBFGS++ over rotation and orthogonal translation.
/// @note Detects junction or corner areas and skips them for optimization
///
/// to reduce error for wide-range interpolation like cubic.

#pragma once

#include <imgproc/mean.hpp>

#include <Eigen/Core>

#include <LBFGSB.h>
#include <algorithm>
#include <cstddef>
#include <exception>
#include <iostream>
#include <limits>
#include <vector>

namespace lsfm {

/// @brief Stop criterion of the line optimizer.
enum class LineOptimizerStop : int {
  OBJECTIVE_DELTA = 0,  ///< @brief Stop when one iteration changes the objective by less than threshold * max(|f|, 1).
  GRADIENT_NORM = 1     ///< @brief Stop when the max norm of the projected gradient falls below the threshold.
};

/// @brief Solver settings of the line optimizer.
///
/// The objective is the mean gradient magnitude, in the units of the
/// magnitude image; the objective-delta test is relative to it once it
/// exceeds 1, the gradient test is absolute.
struct LineOptimizerOptions {
  LineOptimizerStop stop = LineOptimizerStop::OBJECTIVE_DELTA;  ///< @brief Stop criterion.
  double stop_delta = 1e-7;                                     ///< @brief Threshold of the stop criterion.
  int max_iterations = 0;                                       ///< @brief Iteration limit, 0 for the default of 200.
  bool verbose = false;                                         ///< @brief Print each objective evaluation to stdout.
};

namespace detail {

/// @brief Best point seen by the objective, shared across the solver's copies of it.
struct BestPoint {
  Eigen::Vector2d x{Eigen::Vector2d::Zero()};              ///< @brief Parameters (d, r) of the best value.
  double value{-std::numeric_limits<double>::infinity()};  ///< @brief Best mean magnitude.
};

/// @brief Negated mean magnitude over (d, r), with a central-difference gradient.
///
/// The solver minimizes, so the objective is the negated mean of @p Eval. It
/// works in coordinates scaled to [-1, 1] per parameter: the shift is in
/// pixels and the rotation in radians, ranges that differ by two orders of
/// magnitude and leave a quasi-Newton solver badly conditioned otherwise.
/// @tparam Eval Callable `double(double d, double r)` returning the mean magnitude.
template <class Eval>
class NegatedMeanObjective {
 public:
  /// @brief Construct the objective.
  /// @param eval Mean magnitude as a function of shift and rotation.
  /// @param center Center of the box, in (d, r).
  /// @param half_width Half width of the box, in (d, r).
  /// @param step Step of the central difference, in the units of (d, r).
  /// @param verbose Print each evaluation.
  NegatedMeanObjective(
      const Eval& eval, const Eigen::Vector2d& center, const Eigen::Vector2d& half_width, double step, bool verbose)
      : eval_(eval), center_(center), half_width_(half_width), step_(step), verbose_(verbose), best_() {}

  /// @brief Map scaled coordinates to (d, r).
  /// @param u Scaled coordinates.
  /// @return Shift and rotation.
  Eigen::Vector2d unscale(const Eigen::VectorXd& u) const {
    return center_ + half_width_.cwiseProduct(Eigen::Vector2d(u(0), u(1)));
  }

  /// @brief Evaluate the objective and its gradient.
  /// @param u Scaled parameters.
  /// @param grad Gradient output with respect to @p u.
  /// @return Negated mean magnitude at @p u.
  double operator()(const Eigen::VectorXd& u, Eigen::VectorXd& grad) {
    const Eigen::Vector2d x = unscale(u);
    const double fx = eval_(x(0), x(1));
    if (fx > best_.value) {
      best_.value = fx;
      best_.x = x;
    }
    for (Eigen::Index i = 0; i < 2; ++i) {
      Eigen::Vector2d plus = x;
      Eigen::Vector2d minus = x;
      plus(i) += step_;
      minus(i) -= step_;
      grad(i) = half_width_(i) * (eval_(minus(0), minus(1)) - eval_(plus(0), plus(1))) / (2.0 * step_);
    }
    if (verbose_) std::cout << "d: " << x(0) << " r: " << x(1) << " mean: " << fx << std::endl;
    return -fx;
  }

  /// @brief Best point evaluated so far.
  /// @return Parameters and mean magnitude of the best evaluation.
  const BestPoint& best() const { return best_; }

 private:
  Eval eval_;
  Eigen::Vector2d center_;
  Eigen::Vector2d half_width_;
  double step_;
  bool verbose_;
  BestPoint best_;
};

}  // namespace detail

/// @brief Line segment optimizer using gradient magnitude maximization.
///
/// Optimizes line segment position by adjusting rotation and orthogonal
/// translation to maximize gradient magnitude response along the line.
/// Uses a box-constrained L-BFGS-B solver with a numerical gradient.
/// @tparam mat_type OpenCV matrix element type for gradient magnitude.
template <class mat_type>
struct LineOptimizer {
  /// @brief Iteration limit when LineOptimizerOptions::max_iterations is 0.
  static constexpr int kDefaultIterations = 200;
  /// @brief L-BFGS memory; with two parameters, three corrections hold the full curvature.
  static constexpr int kMemory = 3;
  /// @brief Smallest half width of a search interval, so a degenerate box still scales.
  static constexpr double kMinHalfWidth = 1e-12;

  /// @brief Optimize line parameters for gradient magnitude fit.
  ///
  /// Finds optimal rotation and orthogonal translation to maximize
  /// gradient magnitude response along the line segment.
  /// @tparam FT Floating-point type.
  /// @tparam LPT Line point type template.
  /// @param mag Gradient magnitude image.
  /// @param l Line segment to optimize.
  /// @param d Output orthogonal translation distance (pixels).
  /// @param r Output rotation angle (radians).
  /// @param d_lower Lower bound for distance search (default -1).
  /// @param d_upper Upper bound for distance search (default 1).
  /// @param r_lower Lower bound for rotation search (default -π/180).
  /// @param r_upper Upper bound for rotation search (default π/180).
  /// @param mean_param Parameter for mean calculation.
  /// @param derivative_prec Step of the central-difference gradient.
  /// @param mean_op Mean computation operator.
  /// @param opts Stop criterion and iteration limit.
  /// @return Maximized mean magnitude.
  template <class FT, template <class> class LPT>
  static inline double optimize(const cv::Mat& mag,
                                const LineSegment<FT, LPT>& l,
                                FT& d,
                                FT& r,
                                double d_lower = -1,
                                double d_upper = 1,
                                double r_lower = -CV_PI / 180,
                                double r_upper = CV_PI / 180,
                                double mean_param = 1,
                                double derivative_prec = 1e-7,
                                typename MeanHelper<double, LPT>::func_type mean_op =
                                    Mean<double, mat_type, LinearInterpolator<double, mat_type>>::process,
                                const LineOptimizerOptions& opts = LineOptimizerOptions()) {
    CV_Assert(cv::DataType<mat_type>::type == mag.type());

    const LineSegment<double, LPT> base = l;
    auto eval = [&mag, &base, mean_op, mean_param](double shift, double rot) -> double {
      LineSegment<double, LPT> tmp = base;
      tmp.translateOrtho(shift);
      tmp.rotate(rot, tmp.center());
      return mean_op(mag, tmp, mean_param);
    };
    const Eigen::Vector2d center(0.5 * (d_lower + d_upper), 0.5 * (r_lower + r_upper));
    const Eigen::Vector2d half_width(std::max(0.5 * (d_upper - d_lower), kMinHalfWidth),
                                     std::max(0.5 * (r_upper - r_lower), kMinHalfWidth));
    detail::NegatedMeanObjective<decltype(eval)> objective(eval, center, half_width, derivative_prec, opts.verbose);

    LBFGSpp::LBFGSBParam<double> param;
    param.m = kMemory;
    param.epsilon_rel = 0;
    param.max_iterations = opts.max_iterations > 0 ? opts.max_iterations : kDefaultIterations;
    if (opts.stop == LineOptimizerStop::GRADIENT_NORM) {
      param.epsilon = opts.stop_delta;
      param.past = 0;
    } else {
      param.epsilon = 0;
      param.past = 1;
      param.delta = opts.stop_delta;
    }
    param.check_param();  // Invalid options throw here, outside the solver's try block.
    LBFGSpp::LBFGSBSolver<double> solver(param);

    Eigen::VectorXd u(2);
    u << (static_cast<double>(d) - center(0)) / half_width(0), (static_cast<double>(r) - center(1)) / half_width(1);
    u = u.cwiseMax(-1.0).cwiseMin(1.0);
    double fu = 0;
    try {
      solver.minimize(objective, u, fu, Eigen::VectorXd::Constant(2, -1.0), Eigen::VectorXd::Constant(2, 1.0));
    } catch (const std::exception&) {
      // The line search gives up on a flat or noisy stretch of the objective;
      // the best point evaluated so far is the result.
    }

    // The best evaluation is never worse than the solver's last point, and
    // stays the answer when the line search ended early.
    const detail::BestPoint& best = objective.best();
    const Eigen::Vector2d result = best.x;
    const double value = best.value;
    d = static_cast<FT>(result(0));
    r = static_cast<FT>(result(1));
    return value;
  }

  /// @brief Optimize line segment in place.
  ///
  /// Same as optimize() but applies the optimized parameters directly
  /// to the line segment object.
  /// @tparam FT Floating-point type.
  /// @tparam LPT Line point type template.
  /// @param mag Gradient magnitude image.
  /// @param l Line segment to optimize (modified in place).
  /// @param d_lower Lower bound for distance search.
  /// @param d_upper Upper bound for distance search.
  /// @param r_lower Lower bound for rotation search.
  /// @param r_upper Upper bound for rotation search.
  /// @param mean_param Parameter for mean calculation.
  /// @param derivative_prec Step of the central-difference gradient.
  /// @param mean_op Mean computation operator.
  /// @param opts Stop criterion and iteration limit.
  /// @return Maximized mean magnitude.
  template <class FT, template <class> class LPT>
  static inline double optimize_line(const cv::Mat& mag,
                                     LineSegment<FT, LPT>& l,
                                     double d_lower = -1,
                                     double d_upper = 1,
                                     double r_lower = -CV_PI / 180,
                                     double r_upper = CV_PI / 180,
                                     double mean_param = 1,
                                     double derivative_prec = 1e-7,
                                     typename MeanHelper<double, LPT>::func_type mean_op =
                                         Mean<double, mat_type, LinearInterpolator<double, mat_type>>::process,
                                     const LineOptimizerOptions& opts = LineOptimizerOptions()) {
    FT d = 0, r = 0;
    double ret = optimize(mag, l, d, r, d_lower, d_upper, r_lower, r_upper, mean_param, derivative_prec, mean_op, opts);
    l.translateOrtho(d);
    l.rotate(r, l.center());
    return ret;
  }

  /// @brief Optimize vector of line segments in place.
  ///
  /// Applies optimize_line() to each line segment in the vector.
  /// @tparam FT Floating-point type.
  /// @tparam LPT Line point type template.
  /// @tparam LV Line segment vector type.
  /// @param mag Gradient magnitude image.
  /// @param in Line segments to optimize (modified in place).
  /// @param d_lower Lower bound for distance search.
  /// @param d_upper Upper bound for distance search.
  /// @param r_lower Lower bound for rotation search.
  /// @param r_upper Upper bound for rotation search.
  /// @param mean_param Parameter for mean calculation.
  /// @param derivative_prec Step of the central-difference gradient.
  /// @param mean_op Mean computation operator.
  /// @param opts Stop criterion and iteration limit.
  template <class FT, template <class> class LPT, class LV>
  static inline void optimizeLV(const cv::Mat& mag,
                                LV& in,
                                double d_lower = -1,
                                double d_upper = 1,
                                double r_lower = -CV_PI / 180,
                                double r_upper = CV_PI / 180,
                                FT mean_param = 1,
                                double derivative_prec = 1e-7,
                                typename MeanHelper<double, LPT>::func_type mean_op =
                                    Mean<double, mat_type, LinearInterpolator<double, mat_type>>::process,
                                const LineOptimizerOptions& opts = LineOptimizerOptions()) {
    for (size_t i = 0; i != in.size(); ++i)
      optimize_line(mag, in[i], d_lower, d_upper, r_lower, r_upper, mean_param, derivative_prec, mean_op, opts);
  }

  /// @brief Optimize vector of line segments in place, recording each result.
  /// @tparam FT Floating-point type.
  /// @tparam LPT Line point type template.
  /// @tparam LV Line segment vector type.
  /// @param mag Gradient magnitude image.
  /// @param in Line segments to optimize (modified in place).
  /// @param err Output maximized mean magnitude per line segment.
  /// @param d_lower Lower bound for distance search.
  /// @param d_upper Upper bound for distance search.
  /// @param r_lower Lower bound for rotation search.
  /// @param r_upper Upper bound for rotation search.
  /// @param mean_param Parameter for mean calculation.
  /// @param derivative_prec Step of the central-difference gradient.
  /// @param mean_op Mean computation operator.
  /// @param opts Stop criterion and iteration limit.
  template <class FT, template <class> class LPT, class LV>
  static inline void optimizeLV(const cv::Mat& mag,
                                LV& in,
                                std::vector<double>& err,
                                double d_lower = -1,
                                double d_upper = 1,
                                double r_lower = -CV_PI / 180,
                                double r_upper = CV_PI / 180,
                                double mean_param = 1,
                                double derivative_prec = 1e-7,
                                typename MeanHelper<double, LPT>::func_type mean_op =
                                    Mean<double, mat_type, LinearInterpolator<double, mat_type>>::process,
                                const LineOptimizerOptions& opts = LineOptimizerOptions()) {
    err.resize(in.size());
    for (size_t i = 0; i != in.size(); ++i)
      err[i] =
          optimize_line(mag, in[i], d_lower, d_upper, r_lower, r_upper, mean_param, derivative_prec, mean_op, opts);
  }

  /// @brief Optimize copies of line segments.
  /// @tparam FT Floating-point type.
  /// @tparam LPT Line point type template.
  /// @tparam LV Line segment vector type.
  /// @param mag Gradient magnitude image.
  /// @param in Line segments to optimize.
  /// @param out Output optimized line segments.
  /// @param d_lower Lower bound for distance search.
  /// @param d_upper Upper bound for distance search.
  /// @param r_lower Lower bound for rotation search.
  /// @param r_upper Upper bound for rotation search.
  /// @param mean_param Parameter for mean calculation.
  /// @param derivative_prec Step of the central-difference gradient.
  /// @param mean_op Mean computation operator.
  /// @param opts Stop criterion and iteration limit.
  template <class FT, template <class> class LPT, class LV>
  static inline void optimizeLV(const cv::Mat& mag,
                                const LV& in,
                                LV& out,
                                double d_lower = -1,
                                double d_upper = 1,
                                double r_lower = -CV_PI / 180,
                                double r_upper = CV_PI / 180,
                                double mean_param = 1,
                                double derivative_prec = 1e-7,
                                typename MeanHelper<double, LPT>::func_type mean_op =
                                    Mean<double, mat_type, LinearInterpolator<double, mat_type>>::process,
                                const LineOptimizerOptions& opts = LineOptimizerOptions()) {
    out.resize(in.size());
    for (size_t i = 0; i != in.size(); ++i) {
      out[i] = in[i];
      optimize_line(mag, out[i], d_lower, d_upper, r_lower, r_upper, mean_param, derivative_prec, mean_op, opts);
    }
  }

  /// @brief Optimize copies of line segments, recording each result.
  /// @tparam FT Floating-point type.
  /// @tparam LPT Line point type template.
  /// @tparam LV Line segment vector type.
  /// @param mag Gradient magnitude image.
  /// @param in Line segments to optimize.
  /// @param out Output optimized line segments.
  /// @param err Output maximized mean magnitude per line segment.
  /// @param d_lower Lower bound for distance search.
  /// @param d_upper Upper bound for distance search.
  /// @param r_lower Lower bound for rotation search.
  /// @param r_upper Upper bound for rotation search.
  /// @param mean_param Parameter for mean calculation.
  /// @param derivative_prec Step of the central-difference gradient.
  /// @param mean_op Mean computation operator.
  /// @param opts Stop criterion and iteration limit.
  template <class FT, template <class> class LPT, class LV>
  static inline void optimizeLV(const cv::Mat& mag,
                                const LV& in,
                                LV& out,
                                std::vector<double>& err,
                                double d_lower = -1,
                                double d_upper = 1,
                                double r_lower = -CV_PI / 180,
                                double r_upper = CV_PI / 180,
                                double mean_param = 1,
                                double derivative_prec = 1e-7,
                                typename MeanHelper<double, LPT>::func_type mean_op =
                                    Mean<double, mat_type, LinearInterpolator<double, mat_type>>::process,
                                const LineOptimizerOptions& opts = LineOptimizerOptions()) {
    out.resize(in.size());
    err.resize(in.size());
    for (size_t i = 0; i != in.size(); ++i) {
      out[i] = in[i];
      err[i] =
          optimize_line(mag, out[i], d_lower, d_upper, r_lower, r_upper, mean_param, derivative_prec, mean_op, opts);
    }
  }
};

}  // namespace lsfm
