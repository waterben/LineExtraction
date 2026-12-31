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
/// gradient magnitude response, over rotation and orthogonal translation
/// within a box. The default solver is the box-constrained L-BFGS-B of
/// LBFGS++. A build with `--//tools/bazel/features:cppoptlib=true` defines
/// LSFM_LINE_OPTIMIZER_CPPOPTLIB and switches to cppoptlib, which also offers
/// BFGS and conjugate gradient (see LineOptimizerMethod).
/// @note Detects junction or corner areas and skips them for optimization
///
/// to reduce error for wide-range interpolation like cubic.

#pragma once

#include <imgproc/mean.hpp>

#include <Eigen/Core>

#include <LBFGSB.h>
#ifdef LSFM_LINE_OPTIMIZER_CPPOPTLIB
#  include <cppoptlib/function.h>
#  include <cppoptlib/linesearch/armijo.h>
#  include <cppoptlib/solver/bfgs.h>
#  include <cppoptlib/solver/lbfgsb.h>
#  include <cppoptlib/solver/solver.h>
#endif
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <functional>
#include <iostream>
#include <limits>
#include <vector>

namespace lsfm {

/// @brief Stop criterion of the line optimizer.
enum class LineOptimizerStop : int {
  OBJECTIVE_DELTA = 0,  ///< @brief Stop when one iteration changes the objective by less than threshold * max(|f|, 1).
  GRADIENT_NORM = 1     ///< @brief Stop when the max norm of the projected gradient falls below the threshold.
};

/// @brief Search method of the line optimizer.
///
/// Only the cppoptlib backend runs BFGS and CG; the LBFGS++ backend runs
/// L-BFGS-B for every value. The values match PrecisionSearchStrategy.
enum class LineOptimizerMethod : int {
  BFGS = 0,   ///< @brief BFGS, kept in the box by a sine transform of each parameter.
  LBFGS = 1,  ///< @brief Box-constrained L-BFGS-B.
  CG = 2      ///< @brief Polak-Ribiere conjugate gradient, kept in the box by a sine transform of each parameter.
};

/// @brief Solver library of the line optimizer.
enum class LineOptimizerBackend : int {
  LBFGSPP = 0,   ///< @brief LBFGS++: L-BFGS-B only.
  CPPOPTLIB = 1  ///< @brief cppoptlib: BFGS, L-BFGS-B and CG; needs LSFM_LINE_OPTIMIZER_CPPOPTLIB.
};

#ifdef LSFM_LINE_OPTIMIZER_CPPOPTLIB
/// @brief Whether this build has the cppoptlib backend.
inline constexpr bool kLineOptimizerHasCppoptlib = true;
/// @brief Backend LineOptimizerOptions uses unless told otherwise.
inline constexpr LineOptimizerBackend kDefaultLineOptimizerBackend = LineOptimizerBackend::CPPOPTLIB;
#else
/// @brief Whether this build has the cppoptlib backend.
inline constexpr bool kLineOptimizerHasCppoptlib = false;
/// @brief Backend LineOptimizerOptions uses unless told otherwise.
inline constexpr LineOptimizerBackend kDefaultLineOptimizerBackend = LineOptimizerBackend::LBFGSPP;
#endif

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
  LineOptimizerMethod method = LineOptimizerMethod::LBFGS;      ///< @brief Search method; see LineOptimizerMethod.
  /// @brief Solver library; CPPOPTLIB falls back to LBFGSPP in a build without it.
  LineOptimizerBackend backend = kDefaultLineOptimizerBackend;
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
  Eigen::Vector2d unscale(const Eigen::Vector2d& u) const { return center_ + half_width_.cwiseProduct(u); }

  /// @brief Evaluate the objective and, if requested, its gradient.
  /// @param u Scaled parameters.
  /// @param grad Gradient output with respect to @p u, or nullptr.
  /// @return Negated mean magnitude at @p u.
  double evaluate(const Eigen::Vector2d& u, Eigen::Vector2d* grad) {
    const Eigen::Vector2d x = unscale(u);
    const double fx = eval_(x(0), x(1));
    if (fx > best_.value) {
      best_.value = fx;
      best_.x = x;
    }
    if (grad != nullptr) {
      for (Eigen::Index i = 0; i < 2; ++i) {
        Eigen::Vector2d plus = x;
        Eigen::Vector2d minus = x;
        plus(i) += step_;
        minus(i) -= step_;
        (*grad)(i) = half_width_(i) * (eval_(minus(0), minus(1)) - eval_(plus(0), plus(1))) / (2.0 * step_);
      }
    }
    if (verbose_) std::cout << "d: " << x(0) << " r: " << x(1) << " mean: " << fx << std::endl;
    return -fx;
  }

  /// @brief Evaluate in the calling convention of LBFGS++.
  /// @param u Scaled parameters.
  /// @param grad Gradient output with respect to @p u.
  /// @return Negated mean magnitude at @p u.
  double operator()(const Eigen::VectorXd& u, Eigen::VectorXd& grad) {
    Eigen::Vector2d g;
    const double f = evaluate(Eigen::Vector2d(u(0), u(1)), &g);
    grad(0) = g(0);
    grad(1) = g(1);
    return f;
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

/// @brief Run the LBFGS++ L-BFGS-B solver on the scaled box [-1, 1]^2.
/// @tparam Objective A NegatedMeanObjective.
/// @param objective Objective, which records the best point evaluated.
/// @param u Scaled start point, inside the box.
/// @param opts Stop criterion and iteration limit.
/// @param iterations Iteration limit to use.
/// @param memory Number of L-BFGS corrections.
template <class Objective>
void solve_lbfgspp(
    Objective& objective, const Eigen::Vector2d& u, const LineOptimizerOptions& opts, int iterations, int memory) {
  LBFGSpp::LBFGSBParam<double> param;
  param.m = memory;
  param.epsilon_rel = 0;
  param.max_iterations = iterations;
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

  Eigen::VectorXd x = u;
  double fx = 0;
  try {
    solver.minimize(objective, x, fx, Eigen::VectorXd::Constant(2, -1.0), Eigen::VectorXd::Constant(2, 1.0));
  } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): handled, see below.
    // The line search gives up on a flat or noisy stretch of the objective;
    // the best point evaluated so far is the result.
  }
}

#ifdef LSFM_LINE_OPTIMIZER_CPPOPTLIB
/// @brief A NegatedMeanObjective in cppoptlib's calling convention.
///
/// With @p Sine, each parameter is u = sin(w) over an unbounded w, which keeps
/// an unconstrained solver (BFGS, CG) inside the box [-1, 1]^2.
/// @tparam Objective A NegatedMeanObjective.
/// @tparam Sine Whether the solver works on the sine-transformed parameters.
template <class Objective, bool Sine>
class CppoptlibObjective : public cppoptlib::function::FunctionCRTP<CppoptlibObjective<Objective, Sine>,
                                                                    double,
                                                                    cppoptlib::function::DifferentiabilityMode::First,
                                                                    2> {
 public:
  using VectorType = Eigen::Vector2d;  ///< @brief Solver parameters.

  /// @brief Wrap an objective.
  /// @param objective The objective, updated on every evaluation.
  explicit CppoptlibObjective(Objective& objective) : objective_(objective) {}

  /// @brief Map solver parameters to the scaled box.
  /// @param w Solver parameters.
  /// @return Scaled parameters in [-1, 1]^2.
  static Eigen::Vector2d to_box(const VectorType& w) {
    if constexpr (Sine) {
      return Eigen::Vector2d(std::sin(w(0)), std::sin(w(1)));
    } else {
      return w;
    }
  }

  /// @brief Evaluate the objective and, if requested, its gradient.
  /// @param w Solver parameters.
  /// @param grad Gradient output with respect to @p w, or nullptr.
  /// @return Negated mean magnitude.
  double operator()(const VectorType& w, VectorType* grad = nullptr) const {
    Eigen::Vector2d g;
    const double f = objective_.get().evaluate(to_box(w), grad != nullptr ? &g : nullptr);
    if (grad != nullptr) {
      if constexpr (Sine) {
        *grad = g.cwiseProduct(Eigen::Vector2d(std::cos(w(0)), std::cos(w(1))));
      } else {
        *grad = g;
      }
    }
    return f;
  }

 private:
  std::reference_wrapper<Objective> objective_;
};

/// @brief Polak-Ribiere conjugate gradient on cppoptlib's solver base.
///
/// cppoptlib's own ConjugatedGradientDescent never restarts, so once its
/// Fletcher-Reeves direction stops pointing downhill its Armijo search accepts
/// an uphill step and the run ends far from the optimum. This one uses
/// Polak-Ribiere with beta clamped at zero, as dlib's CG did, and falls back to
/// steepest descent whenever the direction is not a descent direction. The
/// trial step is capped, so the line search does not wrap around the sine
/// transform.
/// @tparam Function A CppoptlibObjective.
template <class Function>
class RestartedConjugateGradient
    : public cppoptlib::solver::Solver<Function, cppoptlib::function::FunctionState<double, 2>> {
 public:
  using StateType = cppoptlib::function::FunctionState<double, 2>;    ///< @brief Solver state.
  using Superclass = cppoptlib::solver::Solver<Function, StateType>;  ///< @brief cppoptlib solver base.
  using ProgressType = typename Superclass::ProgressType;             ///< @brief Progress and stop criteria.
  using Superclass::Superclass;

  /// @brief Forget the previous direction.
  void InitializeSolver(const Function& /*function*/, const StateType& /*initial_state*/) override {
    has_direction_ = false;
  }

  /// @brief Take one conjugate-gradient step with an Armijo line search.
  /// @param function Objective.
  /// @param current Current state.
  /// @return Next state.
  StateType OptimizationStep(const Function& function,
                             const StateType& current,
                             const ProgressType& /*progress*/) override {
    Eigen::Vector2d gradient;
    function(current.x, &gradient);
    if (has_direction_ && previous_gradient_.squaredNorm() > 0) {
      const double beta = std::max(0.0, gradient.dot(gradient - previous_gradient_) / previous_gradient_.squaredNorm());
      direction_ = -gradient + beta * direction_;
      if (direction_.dot(gradient) >= 0) direction_ = -gradient;
    } else {
      direction_ = -gradient;
    }
    previous_gradient_ = gradient;
    has_direction_ = true;
    // Armijo starts from a unit step; cap it so it stays within a quarter
    // turn of the sine transform instead of wrapping around it.
    const double longest = direction_.lpNorm<Eigen::Infinity>();
    if (longest > kMaxStep) direction_ *= kMaxStep / longest;
    const double rate = cppoptlib::solver::linesearch::Armijo<Function, 1>::Search(current.x, direction_, function);
    // Evaluate the new state here: with a fixed dimension, cppoptlib takes an
    // unevaluated state as evaluated and would stop on a zero objective change.
    return StateType(function, Eigen::Vector2d(current.x + rate * direction_));
  }

 private:
  Eigen::Vector2d previous_gradient_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d direction_{Eigen::Vector2d::Zero()};
  bool has_direction_ = false;
  static constexpr double kMaxStep = 0.5;  // Longest first trial step per parameter, in radians of the transform.
};

/// @brief Run a cppoptlib solver until the options' stop criterion holds.
/// @tparam Solver A cppoptlib solver type.
/// @tparam Function A CppoptlibObjective.
/// @param solver Solver, bounds already set where it takes them.
/// @param function Objective.
/// @param start Start point in the solver's parameters.
/// @param opts Stop criterion.
/// @param iterations Iteration limit to use.
template <class Solver, class Function>
void run_cppoptlib(Solver& solver,
                   const Function& function,
                   const Eigen::Vector2d& start,
                   const LineOptimizerOptions& opts,
                   int iterations) {
  auto& stop = solver.stopping_progress;
  stop.x_delta = 0;
  stop.f_delta_relative = true;
  stop.gradient_norm_relative = false;
  stop.f_delta_violations = 1;
  if (opts.stop == LineOptimizerStop::GRADIENT_NORM) {
    stop.f_delta = 0;
    stop.gradient_norm = opts.stop_delta;
  } else {
    stop.f_delta = opts.stop_delta;
    stop.gradient_norm = 0;
  }
  stop.num_iterations = static_cast<std::size_t>(iterations);
  // Minimize evaluates the start itself; value and gradient are given as zero
  // only so that the state it copies holds no uninitialized numbers.
  const cppoptlib::function::FunctionState<double, 2> initial(start, 0.0, Eigen::Vector2d::Zero());
  try {
    static_cast<void>(solver.Minimize(function, initial));
  } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): handled, see below.
    // As with LBFGS++: the best point evaluated so far is the result.
  }
}

/// @brief Start coordinate beyond which a sine-transformed solver cannot move, in the scaled box.
///
/// The gradient of the transformed objective carries a factor cos(w) =
/// sqrt(1 - u^2), which is 0.44 here and 0 on the bound. A start beyond this
/// lies in the singular zone around the bound; every start inside is kept,
/// however far from the center.
constexpr double kSineSingularStart = 0.9;

/// @brief Where a start from the singular zone is moved to, in the scaled box.
///
/// The gradient factor is 0.87 here. A start moved only to the edge of the
/// singular zone, where the factor is 0.44, made BFGS fail to reach an optimum
/// inside more often.
constexpr double kSineRelocatedStart = 0.5;

/// @brief Run the cppoptlib solver that @p opts names on the scaled box [-1, 1]^2.
/// @tparam Objective A NegatedMeanObjective.
/// @param objective Objective, which records the best point evaluated.
/// @param u Scaled start point, inside the box.
/// @param opts Method, stop criterion and iteration limit.
/// @param iterations Iteration limit to use.
template <class Objective>
void solve_cppoptlib(Objective& objective, const Eigen::Vector2d& u, const LineOptimizerOptions& opts, int iterations) {
  if (opts.method == LineOptimizerMethod::LBFGS) {
    using Function = CppoptlibObjective<Objective, false>;
    cppoptlib::solver::Lbfgsb<Function, 3> solver;
    solver.SetBounds(Eigen::Vector2d::Constant(-1.0), Eigen::Vector2d::Constant(1.0));
    run_cppoptlib(solver, Function(objective), u, opts, iterations);
    return;
  }
  using Function = CppoptlibObjective<Objective, true>;
  // A start on a bound maps to w = +-pi/2, where d(sin w)/dw = cos w vanishes:
  // the solver sees a zero gradient and cannot step inward. Only a coordinate
  // in that singular zone, beyond kSineSingularStart, is moved, to
  // kSineRelocatedStart; a start inside is the caller's choice and stays. The
  // bound stays reachable: when the optimum lies on it, the gradient at the
  // moved start points there. The original start is evaluated and kept, so a
  // flat stretch around the moved start cannot lose a good one.
  Eigen::Vector2d inside = u;
  for (int i = 0; i < 2; ++i) {
    if (std::abs(u(i)) > kSineSingularStart) inside(i) = std::copysign(kSineRelocatedStart, u(i));
  }
  // Record the original start, which the solver never evaluates once it moved.
  if (!inside.isApprox(u, 0.0)) objective.evaluate(u, nullptr);
  const Eigen::Vector2d w(std::asin(inside(0)), std::asin(inside(1)));
  if (opts.method == LineOptimizerMethod::CG) {
    RestartedConjugateGradient<Function> solver;
    run_cppoptlib(solver, Function(objective), w, opts, iterations);
  } else {
    cppoptlib::solver::Bfgs<Function> solver;
    run_cppoptlib(solver, Function(objective), w, opts, iterations);
  }
}
#endif

}  // namespace detail

/// @brief Line segment optimizer using gradient magnitude maximization.
///
/// Optimizes line segment position by adjusting rotation and orthogonal
/// translation to maximize gradient magnitude response along the line.
/// Uses a numerical gradient and the solver LineOptimizerOptions selects.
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
  /// @param opts Solver settings: method, backend, stop criterion and iteration limit.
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

    const LineSegment<double, LPT>& base = l;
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

    Eigen::Vector2d u((static_cast<double>(d) - center(0)) / half_width(0),
                      (static_cast<double>(r) - center(1)) / half_width(1));
    u = u.cwiseMax(-1.0).cwiseMin(1.0);
    const int iterations = opts.max_iterations > 0 ? opts.max_iterations : kDefaultIterations;
#ifdef LSFM_LINE_OPTIMIZER_CPPOPTLIB
    if (opts.backend == LineOptimizerBackend::CPPOPTLIB) {
      detail::solve_cppoptlib(objective, u, opts, iterations);
    } else {
      detail::solve_lbfgspp(objective, u, opts, iterations, kMemory);
    }
#else
    detail::solve_lbfgspp(objective, u, opts, iterations, kMemory);
#endif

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
  /// @param opts Solver settings: method, backend, stop criterion and iteration limit.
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
  /// @param opts Solver settings: method, backend, stop criterion and iteration limit.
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
  /// @param opts Solver settings: method, backend, stop criterion and iteration limit.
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
  /// @param opts Solver settings: method, backend, stop criterion and iteration limit.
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
  /// @param opts Solver settings: method, backend, stop criterion and iteration limit.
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
