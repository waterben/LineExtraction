//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file precision_optimize.hpp
/// @brief Headless line precision optimization wrapper.
///
/// Provides a GUI-independent interface to the LineOptimizer from
/// libs/geometry/, encapsulating the search/stop strategy selection
/// and parameter configuration. Designed for use from both C++ and Python.

#pragma once

#include <geometry/line.hpp>
#include <geometry/line_optimizer.hpp>
#include <imgproc/mean.hpp>
#include <opencv2/core.hpp>
#include <utility/value_manager.hpp>

#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace lsfm {

/// @brief Search strategy enumeration for precision optimization.
///
/// Only a build with the cppoptlib solver (`--//tools/bazel/features:cppoptlib=true`)
/// runs BFGS and CG; the default LBFGS++ solver runs L-BFGS-B for every value.
/// The values match LineOptimizerMethod.
enum class PrecisionSearchStrategy : int {
  BFGS = 0,   ///< @brief BFGS quasi-Newton method.
  LBFGS = 1,  ///< @brief Box-constrained L-BFGS-B.
  CG = 2      ///< @brief Conjugate gradient.
};

/// @brief Stop strategy enumeration for precision optimization.
enum class PrecisionStopStrategy : int {
  DELTA = 0,     ///< @brief Stop when objective delta < threshold.
  GRAD_NORM = 1  ///< @brief Stop when gradient norm < threshold.
};

/// @brief Interpolation mode for gradient sampling.
enum class InterpolationMode : int {
  NEAREST = 0,        ///< @brief Nearest neighbor.
  NEAREST_ROUND = 1,  ///< @brief Fast rounded nearest neighbor.
  BILINEAR = 2,       ///< @brief Bilinear interpolation.
  BICUBIC = 3         ///< @brief Bicubic interpolation.
};

/// @brief Headless precision optimizer for line segments.
///
/// Wraps the LineOptimizer from libs/geometry/ with a clean interface
/// that encapsulates the strategy selection boilerplate. All parameters
/// are accessible via ValueManager for programmatic configuration. Setting a
/// name that is not a parameter throws std::invalid_argument.
///
/// @code{cpp}
/// PrecisionOptimize optimizer;
/// optimizer.value("search_strategy", 0);  // BFGS
/// optimizer.value("stop_strategy", 0);    // Delta
///
/// auto result = optimizer.optimize_all(magnitude, line_segments);
/// @endcode
class PrecisionOptimize : public ValueManager {
 public:
  /// @brief Line segment type that is optimized.
  using LineSegmentType = LineSegment<double>;
  /// @brief List of line segments.
  using LineSegmentVector = std::vector<LineSegmentType>;
  /// @brief Function that computes the mean magnitude along a line.
  using MeanFunc = MeanHelper<double, Vec2>::func_type;

  /// @brief The mean magnitude of a line over a grid of shifts and rotations, see surface().
  struct Surface {
    cv::Mat values{};         ///< @brief CV_64F, one row per rotation and one column per shift.
    double value{0};          ///< @brief Mean magnitude of the line as it is.
    double best_shift{0};     ///< @brief Shift the optimizer finds from the line, in pixels.
    double best_rotation{0};  ///< @brief Rotation the optimizer finds from the line, in degrees.
    double best_value{0};     ///< @brief Mean magnitude there.
  };

  /// @brief Construct with default parameters.
  PrecisionOptimize()
      : ValueManager(),
        search_range_d_(1.0),
        search_range_r_(1.0),
        interpolation_(InterpolationMode::BILINEAR),
        search_strategy_(PrecisionSearchStrategy::BFGS),
        stop_strategy_(PrecisionStopStrategy::DELTA),
        stop_delta_(1e-7),
        max_iterations_(0),
        derivative_precision_(1e-7),
        mean_param_(1.0),
        use_sampled_(false),
        use_fast_(false) {
    init();
  }

  /// @brief Construct from initializer list.
  /// @param il Initializer list of named parameters.
  /// @throws std::invalid_argument If a name is not a parameter.
  explicit PrecisionOptimize(InitializerList il) : PrecisionOptimize() { value(il); }

  /// @brief Construct from named value vector.
  /// @param nv Named value vector.
  /// @throws std::invalid_argument If a name is not a parameter.
  explicit PrecisionOptimize(const NameValueVector& nv) : PrecisionOptimize() { value(nv); }

  virtual ~PrecisionOptimize() = default;

  /// @brief Optimize a single line segment.
  /// @param magnitude Gradient magnitude image.
  /// @param line Line segment to optimize (modified in place).
  /// @return Maximized mean magnitude along the optimized line segment.
  double optimize_line(const cv::Mat& magnitude, LineSegmentType& line) const {
    double d = 0, r = 0;
    double d_lower = -search_range_d_;
    double d_upper = search_range_d_;
    double r_lower = -search_range_r_ * CV_PI / 180.0;
    double r_upper = search_range_r_ * CV_PI / 180.0;

    double result = dispatch_optimize(magnitude, line, d, r, d_lower, d_upper, r_lower, r_upper);
    line.translateOrtho(d);
    line.rotate(r, line.center());
    return result;
  }

  /// @brief Sample the quality the optimizer maximizes around a line.
  ///
  /// The columns run over the shifts from -search_range_d to search_range_d and the rows over the rotations from
  /// -search_range_r to search_range_r, both ends included. A cell is the mean magnitude of the line shifted along
  /// its normal and then rotated about its center, read with the same interpolation and sampling as optimize_line().
  /// With an odd number of samples the middle cell is the line as it is. A line without a sample in the image
  /// reads as 0. The rows are computed in parallel with cv::parallel_for_.
  /// @param magnitude Gradient magnitude image, CV_32FC1 or CV_32SC1.
  /// @param line Line segment, not changed.
  /// @param shift_samples Number of shifts, at least 2.
  /// @param rotation_samples Number of rotations, at least 2.
  /// @return The grid, the value at the line, and what the optimizer finds from there.
  /// @throws std::invalid_argument For fewer than 2 samples or another magnitude type.
  Surface surface(const cv::Mat& magnitude,
                  const LineSegmentType& line,
                  int shift_samples,
                  int rotation_samples) const {
    if (shift_samples < 2 || rotation_samples < 2) {
      throw std::invalid_argument("PrecisionOptimize::surface needs at least 2 shift and rotation samples, got " +
                                  std::to_string(shift_samples) + " and " + std::to_string(rotation_samples));
    }
    if (magnitude.type() != CV_32FC1 && magnitude.type() != CV_32SC1) {
      throw std::invalid_argument("PrecisionOptimize::surface needs a magnitude of one channel of float32 or int32");
    }

    const MeanFunc mean = magnitude.type() == CV_32FC1 ? get_mean_func<float>() : get_mean_func<int>();
    const double rotation_range = search_range_r_ * CV_PI / 180.0;
    const auto at = [&](double shift, double rotation) {
      LineSegmentType moved = line;
      moved.translateOrtho(shift);
      moved.rotate(rotation, moved.center());
      return mean(magnitude, moved, mean_param_);
    };
    // from -range to range; exactly 0 in the middle of an odd number of samples
    const auto position = [](int i, int samples, double range) {
      return range * ((2.0 * i - (samples - 1)) / (samples - 1));
    };

    Surface result;
    result.values.create(rotation_samples, shift_samples, CV_64F);
    cv::parallel_for_(cv::Range(0, rotation_samples), [&](const cv::Range& rows) {
      for (int row = rows.start; row < rows.end; ++row) {
        const double rotation = position(row, rotation_samples, rotation_range);
        double* values = result.values.ptr<double>(row);
        for (int col = 0; col < shift_samples; ++col) {
          values[col] = at(position(col, shift_samples, search_range_d_), rotation);
        }
      }
    });
    result.value = at(0, 0);

    double d = 0, r = 0;
    result.best_value =
        dispatch_optimize(magnitude, line, d, r, -search_range_d_, search_range_d_, -rotation_range, rotation_range);
    result.best_shift = d;
    result.best_rotation = r * 180.0 / CV_PI;
    return result;
  }

  /// @brief Optimize all line segments in a vector.
  /// @param magnitude Gradient magnitude image.
  /// @param lines Line segments to optimize (modified in place).
  /// @return Maximized mean magnitude along each optimized line segment.
  std::vector<double> optimize_all(const cv::Mat& magnitude, LineSegmentVector& lines) const {
    std::vector<double> means(lines.size());
    for (std::size_t i = 0; i < lines.size(); ++i) {
      means[i] = optimize_line(magnitude, lines[i]);
    }
    return means;
  }

  /// @brief Optimize line segments to new output vector.
  /// @param magnitude Gradient magnitude image.
  /// @param input Input line segments (unchanged).
  /// @param output Output optimized line segments.
  /// @return Maximized mean magnitude along each optimized line segment.
  std::vector<double> optimize_copy(const cv::Mat& magnitude,
                                    const LineSegmentVector& input,
                                    LineSegmentVector& output) const {
    output = input;
    return optimize_all(magnitude, output);
  }

 protected:
  /// @brief Reports a value set for a name that is not a parameter.
  /// @param name The name.
  /// @throws std::invalid_argument Always; the message lists the parameters.
  void unknownName(const std::string& name) override {
    std::string known;
    for (const auto& entry : values_) known += (known.empty() ? "" : ", ") + entry.first;
    throw std::invalid_argument("PrecisionOptimize has no parameter '" + name + "', only " + known);
  }

 private:
  double search_range_d_;                    ///< @brief Orthogonal distance search range (pixels).
  double search_range_r_;                    ///< @brief Rotation search range (degrees).
  InterpolationMode interpolation_;          ///< @brief Interpolation mode for gradient sampling.
  PrecisionSearchStrategy search_strategy_;  ///< @brief Search method (cppoptlib builds only).
  PrecisionStopStrategy stop_strategy_;      ///< @brief Stop criterion.
  double stop_delta_;                        ///< @brief Stop criterion threshold.
  int max_iterations_;                       ///< @brief Max iterations (0 = solver default).
  double derivative_precision_;              ///< @brief Numerical derivative delta.
  double mean_param_;                        ///< @brief Distance of the samples in pixels, or their number.
  bool use_sampled_;                         ///< @brief Take mean_param_ samples along each line.
  bool use_fast_;                            ///< @brief Use fast interpolation.

  /// @brief Register parameters with ValueManager.
  void init() {
    this->template addOwned<PrecisionOptimize>(
        "search_range_d",
        [](PrecisionOptimize& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.search_range_d_ = static_cast<double>(v);
          return Value(obj.search_range_d_);
        },
        "Orthogonal distance search range in pixels");
    this->template addOwned<PrecisionOptimize>(
        "search_range_r",
        [](PrecisionOptimize& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.search_range_r_ = static_cast<double>(v);
          return Value(obj.search_range_r_);
        },
        "Rotation search range in degrees");
    this->template addOwned<PrecisionOptimize>(
        "interpolation",
        [](PrecisionOptimize& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.interpolation_ = static_cast<InterpolationMode>(static_cast<int>(v));
          return Value(static_cast<int>(obj.interpolation_));
        },
        "Interpolation: 0=nearest, 1=nearest_round, 2=bilinear, 3=bicubic");
    this->template addOwned<PrecisionOptimize>(
        "search_strategy",
        [](PrecisionOptimize& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE)
            obj.search_strategy_ = static_cast<PrecisionSearchStrategy>(static_cast<int>(v));
          return Value(static_cast<int>(obj.search_strategy_));
        },
        "Search strategy: 0=BFGS, 1=L-BFGS-B, 2=CG (BFGS and CG need the cppoptlib build; "
        "otherwise every value runs L-BFGS-B)");
    this->template addOwned<PrecisionOptimize>(
        "stop_strategy",
        [](PrecisionOptimize& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE)
            obj.stop_strategy_ = static_cast<PrecisionStopStrategy>(static_cast<int>(v));
          return Value(static_cast<int>(obj.stop_strategy_));
        },
        "Stop strategy: 0=delta, 1=gradient_norm");
    this->template addOwned<PrecisionOptimize>(
        "stop_delta",
        [](PrecisionOptimize& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.stop_delta_ = static_cast<double>(v);
          return Value(obj.stop_delta_);
        },
        "Stop criterion threshold");
    this->template addOwned<PrecisionOptimize>(
        "max_iterations",
        [](PrecisionOptimize& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.max_iterations_ = static_cast<int>(v);
          return Value(obj.max_iterations_);
        },
        "Maximum iterations (0 = the solver default of 200)");
    this->template addOwned<PrecisionOptimize>(
        "derivative_precision",
        [](PrecisionOptimize& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.derivative_precision_ = static_cast<double>(v);
          return Value(obj.derivative_precision_);
        },
        "Numerical derivative delta");
    this->template addOwned<PrecisionOptimize>(
        "mean_param",
        [](PrecisionOptimize& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.mean_param_ = static_cast<double>(v);
          return Value(obj.mean_param_);
        },
        "Pixels between two samples, or their number with use_sampled");
    this->template addOwned<PrecisionOptimize>(
        "use_sampled",
        [](PrecisionOptimize& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.use_sampled_ = v.getBool();
          return Value(obj.use_sampled_);
        },
        "Take mean_param samples along each line");
    this->template addOwned<PrecisionOptimize>(
        "use_fast",
        [](PrecisionOptimize& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.use_fast_ = v.getBool();
          return Value(obj.use_fast_);
        },
        "Use fast interpolation");
  }

  /// @brief Get mean function for the current interpolation settings.
  /// @tparam MT Matrix element type.
  /// @return Mean computation function pointer.
  template <class MT>
  MeanFunc get_mean_func() const {
    // Select interpolation type and mean computation variant.
    // Explicit template argument <Vec2> and static_cast are required because
    // process() is a member function template and the ternary operator cannot
    // deduce a common type from different class function pointers.
    int idx = static_cast<int>(interpolation_);
    switch (idx) {
      case 0:
        if (use_sampled_) {
          if (use_fast_) {
            return static_cast<MeanFunc>(
                FastMeanSampled<double, MT, NearestInterpolator<double, MT>>::template process<Vec2>);
          }
          return static_cast<MeanFunc>(
              MeanSampled<double, MT, NearestInterpolator<double, MT>>::template process<Vec2>);
        }
        if (use_fast_) {
          return static_cast<MeanFunc>(FastMean<double, MT, NearestInterpolator<double, MT>>::template process<Vec2>);
        }
        return static_cast<MeanFunc>(Mean<double, MT, NearestInterpolator<double, MT>>::template process<Vec2>);
      case 1:
        if (use_sampled_) {
          if (use_fast_) {
            return static_cast<MeanFunc>(
                FastMeanSampled<double, MT, FastRoundNearestInterpolator<double, MT>>::template process<Vec2>);
          }
          return static_cast<MeanFunc>(
              MeanSampled<double, MT, FastRoundNearestInterpolator<double, MT>>::template process<Vec2>);
        }
        if (use_fast_) {
          return static_cast<MeanFunc>(
              FastMean<double, MT, FastRoundNearestInterpolator<double, MT>>::template process<Vec2>);
        }
        return static_cast<MeanFunc>(
            Mean<double, MT, FastRoundNearestInterpolator<double, MT>>::template process<Vec2>);
      case 3:
        if (use_sampled_) {
          if (use_fast_) {
            return static_cast<MeanFunc>(
                FastMeanSampled<double, MT, CubicInterpolator<double, MT>>::template process<Vec2>);
          }
          return static_cast<MeanFunc>(MeanSampled<double, MT, CubicInterpolator<double, MT>>::template process<Vec2>);
        }
        if (use_fast_) {
          return static_cast<MeanFunc>(FastMean<double, MT, CubicInterpolator<double, MT>>::template process<Vec2>);
        }
        return static_cast<MeanFunc>(Mean<double, MT, CubicInterpolator<double, MT>>::template process<Vec2>);
      case 2:
      default:
        if (use_sampled_) {
          if (use_fast_) {
            return static_cast<MeanFunc>(
                FastMeanSampled<double, MT, LinearInterpolator<double, MT>>::template process<Vec2>);
          }
          return static_cast<MeanFunc>(MeanSampled<double, MT, LinearInterpolator<double, MT>>::template process<Vec2>);
        }
        if (use_fast_) {
          return static_cast<MeanFunc>(FastMean<double, MT, LinearInterpolator<double, MT>>::template process<Vec2>);
        }
        return static_cast<MeanFunc>(Mean<double, MT, LinearInterpolator<double, MT>>::template process<Vec2>);
    }
  }

  /// @brief Run the optimizer for the magnitude image's element type.
  /// @param mag Gradient magnitude image.
  /// @param line Line segment to optimize.
  /// @param d [in,out] Offset orthogonal to the line.
  /// @param r [in,out] Rotation of the line.
  /// @param d_lower Lower bound of the offset.
  /// @param d_upper Upper bound of the offset.
  /// @param r_lower Lower bound of the rotation.
  /// @param r_upper Upper bound of the rotation.
  /// @return The optimizer's final value.
  double dispatch_optimize(const cv::Mat& mag,
                           const LineSegmentType& line,
                           double& d,
                           double& r,
                           double d_lower,
                           double d_upper,
                           double r_lower,
                           double r_upper) const {
    if (mag.type() == CV_32F) {
      return run_optimizer<float>(mag, line, d, r, d_lower, d_upper, r_lower, r_upper);
    }
    return run_optimizer<int>(mag, line, d, r, d_lower, d_upper, r_lower, r_upper);
  }

  /// @brief Build the solver options and optimize.
  /// @tparam MT Element type of the magnitude image.
  /// @param mag Gradient magnitude image.
  /// @param line Line segment to optimize.
  /// @param d [in,out] Offset orthogonal to the line.
  /// @param r [in,out] Rotation of the line.
  /// @param d_lower Lower bound of the offset.
  /// @param d_upper Upper bound of the offset.
  /// @param r_lower Lower bound of the rotation.
  /// @param r_upper Upper bound of the rotation.
  /// @return The optimizer's final value.
  template <class MT>
  double run_optimizer(const cv::Mat& mag,
                       const LineSegmentType& line,
                       double& d,
                       double& r,
                       double d_lower,
                       double d_upper,
                       double r_lower,
                       double r_upper) const {
    LineOptimizerOptions opts;
    opts.stop = stop_strategy_ == PrecisionStopStrategy::GRAD_NORM ? LineOptimizerStop::GRADIENT_NORM
                                                                   : LineOptimizerStop::OBJECTIVE_DELTA;
    opts.stop_delta = stop_delta_;
    opts.max_iterations = max_iterations_;
    opts.method = static_cast<LineOptimizerMethod>(static_cast<int>(search_strategy_));
    return LineOptimizer<MT>::template optimize<double>(mag, line, d, r, d_lower, d_upper, r_lower, r_upper,
                                                        mean_param_, derivative_precision_, get_mean_func<MT>(), opts);
  }
};

}  // namespace lsfm
