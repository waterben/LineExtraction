//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file magnitude.hpp
/// @brief Magnitude computation policies for image gradients.

#pragma once

#include <imgproc/derivative.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <utility/option_manager.hpp>

#include <cmath>
#include <string>
#include <type_traits>

namespace lsfm {

/// @brief Enumeration of magnitude norm types.
///
/// Indicates how magnitude was computed from gradient components.
enum NormType {
  /// @brief Norm doesn't correspond to gx, gy
  NONE = 0,
  /// @brief L1 norm: |gx| + |gy|
  NORM_L1,
  /// @brief L2 norm: sqrt(gx² + gy²)
  NORM_L2,
  /// @brief Squared L2 norm: gx² + gy²
  NORM_L2SQR
};

/// @brief Quadratic (squared L2) magnitude computation.
///
/// Computes gx² + gy² without square root for speed.
/// Useful when relative magnitude ordering matters but not actual distance.
/// @tparam GT Gradient input type (short, float, or double)
/// @tparam MT Magnitude output type (int, float, or double)
template <class GT = short, class MT = int>
struct QuadraticMagnitude {
  /// @brief Create the operation, which has no state.
  QuadraticMagnitude() {}

  /// @brief Gradient input type
  typedef GT grad_type;
  /// @brief Magnitude output type
  typedef MT mag_type;

  /// @brief Compute squared magnitude of single value.
  /// @param val Input gradient value
  /// @return val² as magnitude type
  inline static MT single(GT val) { return static_cast<MT>(val) * val; }

  /// @brief Compute squared magnitude (double overload for thresholds).
  /// @param val Input value
  /// @return val²
  inline static double singled(double val) { return val * val; }

  /// @brief Compute quadratic magnitude from gradient components.
  ///
  /// For short gradients and an int magnitude, the result saturates at the largest int: two responses of
  /// -32768 give one more than int holds.
  /// @param gx X-direction gradient
  /// @param gy Y-direction gradient
  /// @return gx² + gy²
  inline static MT process(GT gx, GT gy) {
    if constexpr (std::is_same_v<GT, short> && std::is_same_v<MT, int>) {
      const unsigned sum = static_cast<unsigned>(gx * gx) + static_cast<unsigned>(gy * gy);
      // 2^31 is the only sum of two short squares with the top bit set: take one off it, without a branch.
      return static_cast<MT>(sum - (sum >> 31U));
    } else {
      return static_cast<MT>(gx) * gx + static_cast<MT>(gy) * gy;
    }
  }

  /// @brief Compute quadratic magnitude for arrays.
  /// @param gx Pointer to X-gradient array
  /// @param gy Pointer to Y-gradient array
  /// @param[out] qmag Output magnitude array
  /// @param size Number of elements to process
  inline static void process(const GT* gx, const GT* gy, MT* qmag, size_t size) {
    for (size_t i = 0; i != size; ++i) qmag[i] = QuadraticMagnitude<GT, MT>::process(gx[i], gy[i]);
  }

  /// @brief Compute quadratic magnitude from cv::Mat gradient images.
  /// @param gx X-direction gradient matrix
  /// @param gy Y-direction gradient matrix
  /// @param[out] qmag Output magnitude matrix
  inline static void process(const cv::Mat& gx, const cv::Mat& gy, cv::Mat& qmag) {
    CV_Assert(gx.type() == gy.type() && (gx.type() & CV_MAT_DEPTH_MASK) == cv::DataType<GT>::type &&
              gx.rows == gy.rows && gx.cols == gy.cols);
    qmag.create(gx.size(), CV_MAKETYPE(cv::DataType<MT>::type, gx.channels()));
    QuadraticMagnitude<GT, MT>::process(
        gx.ptr<GT>(), gy.ptr<GT>(), qmag.ptr<MT>(),
        static_cast<size_t>(gx.rows) * static_cast<size_t>(gx.cols) * static_cast<size_t>(gx.channels()));
  }

  /// @brief Compute maximum magnitude from derivative max values.
  /// @param dm DerivativeMax containing maximum gradient values
  /// @param intensity Input intensity change (default: 1)
  /// @return Maximum possible magnitude of gradients that end at the limits of their type
  inline static MT max(const DerivativeMax<GT>& dm, GT intensity = 1) {
    return QuadraticMagnitude<GT, MT>::process(cv::saturate_cast<GT>(dm.max_1st * intensity),
                                               cv::saturate_cast<GT>(dm.max_3rd * intensity));
  }

  /// @brief Get magnitude operator name.
  /// @return "qmag"
  inline static const std::string name() { return "qmag"; }

  /// @brief Get norm type.
  /// @return NormType::NORM_L2SQR
  inline static NormType normType() { return NormType::NORM_L2SQR; }
};

/// @brief Euclidean (L2) magnitude computation.
///
/// Computes sqrt(gx² + gy²) for true distance magnitude.
/// @tparam GT Gradient input type (short, float, or double)
/// @tparam MT Magnitude output type (float, double, or int, which truncates toward zero)
template <class GT = short, class MT = float>
struct Magnitude {
  /// @brief Construct the operator.
  Magnitude() {}

  /// @brief Gradient input type
  typedef GT grad_type;
  /// @brief Magnitude output type
  typedef MT mag_type;

  /// @brief Compute absolute magnitude of single value.
  /// @param val Input gradient value
  /// @return sqrt(val²) = |val|
  inline static MT single(GT val) { return std::sqrt(static_cast<MT>(val) * val); }

  /// @brief Compute absolute magnitude (double overload for thresholds).
  /// @param val Input value
  /// @return |val|
  inline static double singled(double val) { return std::sqrt(val * val); }

  /// @brief Compute Euclidean magnitude from gradient components.
  /// @param gx X-direction gradient
  /// @param gy Y-direction gradient
  /// @return sqrt(gx² + gy²), truncated toward zero for an integer magnitude type
  inline static MT process(GT gx, GT gy) {
    if constexpr (std::is_same_v<GT, short> && std::is_same_v<MT, int>) {
      // two responses of -32768 give a square sum of 2^31, one more than int holds
      const unsigned sum = static_cast<unsigned>(gx * gx) + static_cast<unsigned>(gy * gy);
      return static_cast<MT>(std::sqrt(static_cast<double>(sum)));
    } else {
      return std::sqrt(static_cast<MT>(gx) * gx + static_cast<MT>(gy) * gy);
    }
  }

  /// @brief Compute Euclidean magnitude for arrays.
  /// @param gx Pointer to X-gradient array
  /// @param gy Pointer to Y-gradient array
  /// @param[out] mag Output magnitude array
  /// @param size Number of elements to process
  inline static void process(const GT* gx, const GT* gy, MT* mag, size_t size) {
    for (size_t i = 0; i != size; ++i) mag[i] = process(gx[i], gy[i]);
  }

  /// @brief Compute Euclidean magnitude from cv::Mat gradient images.
  ///
  /// Uses cv::magnitude() for float types for efficiency. An integer magnitude type gives each element
  /// as process(GT, GT) does: the Euclidean norm truncated toward zero.
  /// @param gx X-direction gradient matrix
  /// @param gy Y-direction gradient matrix
  /// @param[out] mag Output magnitude matrix of the magnitude type
  inline static void process(const cv::Mat& gx, const cv::Mat& gy, cv::Mat& mag) {
    if constexpr (std::is_integral_v<MT>) {
      // not cv::sqrt, which takes a matrix of any depth but CV_32F for a CV_64F one
      CV_Assert(gx.type() == gy.type() && (gx.type() & CV_MAT_DEPTH_MASK) == cv::DataType<GT>::type &&
                gx.rows == gy.rows && gx.cols == gy.cols);
      mag.create(gx.size(), CV_MAKETYPE(cv::DataType<MT>::type, gx.channels()));
      Magnitude<GT, MT>::process(
          gx.ptr<GT>(), gy.ptr<GT>(), mag.ptr<MT>(),
          static_cast<size_t>(gx.rows) * static_cast<size_t>(gx.cols) * static_cast<size_t>(gx.channels()));
    } else {
      int type = gx.type() & CV_MAT_DEPTH_MASK;
      if ((type == CV_32F || type == CV_64F) && type == cv::DataType<MT>::type)
        cv::magnitude(gx, gy, mag);
      else {
        QuadraticMagnitude<GT, MT>::process(gx, gy, mag);
        cv::sqrt(mag, mag);
      }
    }
  }

  /// @brief Compute maximum magnitude from derivative max values.
  /// @param dm DerivativeMax containing maximum gradient values
  /// @param intensity Input intensity change (default: 1)
  /// @return Maximum possible magnitude of gradients that end at the limits of their type
  inline static MT max(const DerivativeMax<GT>& dm, GT intensity = 1) {
    return Magnitude<GT, MT>::process(cv::saturate_cast<GT>(dm.max_1st * intensity),
                                      cv::saturate_cast<GT>(dm.max_3rd * intensity));
  }

  /// @brief Get magnitude operator name.
  /// @return "mag"
  inline static const std::string name() { return "mag"; }

  /// @brief Get norm type.
  /// @return NormType::NORM_L2
  inline static NormType normType() { return NormType::NORM_L2; }
};


/// @brief Absolute (L1) magnitude computation.
///
/// Computes |gx| + |gy| for Manhattan distance magnitude.
/// Faster than L2 but provides less accurate distance.
/// @tparam GT Gradient input type (short, float, or double)
/// @tparam MT Magnitude output type (int, float, or double)
template <class GT = short, class MT = int>
struct AbsoluteMagnitude {
 public:
  /// @brief Construct the operator.
  AbsoluteMagnitude() {}

  /// @brief Gradient input type
  typedef GT grad_type;
  /// @brief Magnitude output type
  typedef MT mag_type;

  /// @brief Compute absolute magnitude of single value.
  /// @param val Input gradient value
  /// @return |val|
  inline static MT single(GT val) { return std::abs(static_cast<MT>(val)); }

  /// @brief Compute absolute magnitude (double overload for thresholds).
  /// @param val Input value
  /// @return |val|
  inline static double singled(double val) { return std::abs(val); }

  /// @brief Compute absolute magnitude from gradient components.
  /// @param gx X-direction gradient
  /// @param gy Y-direction gradient
  /// @return |gx| + |gy|, at most the largest value of the magnitude type
  inline static MT process(GT gx, GT gy) {
    return cv::saturate_cast<MT>(std::abs(static_cast<MT>(gx)) + std::abs(static_cast<MT>(gy)));
  }

  /// @brief Compute absolute magnitude for arrays.
  /// @param gx Pointer to X-gradient array
  /// @param gy Pointer to Y-gradient array
  /// @param[out] amag Output magnitude array
  /// @param size Number of elements to process
  inline static void process(const GT* gx, const GT* gy, MT* amag, size_t size) {
    for (size_t i = 0; i != size; ++i) amag[i] = AbsoluteMagnitude<GT, MT>::process(gx[i], gy[i]);
  }

  /// @brief Compute absolute magnitude from cv::Mat gradient images.
  /// @param gx X-direction gradient matrix
  /// @param gy Y-direction gradient matrix
  /// @param[out] amag Output magnitude matrix of the magnitude type
  inline static void process(const cv::Mat& gx, const cv::Mat& gy, cv::Mat& amag) {
    CV_Assert(gx.type() == gy.type() && (gx.type() & CV_MAT_DEPTH_MASK) == cv::DataType<GT>::type &&
              gx.rows == gy.rows && gx.cols == gy.cols);
    // headers of their own keep the inputs alive if the output is one of them
    // NOLINTBEGIN(performance-unnecessary-copy-initialization): amag.create() may release what a reference reads.
    const cv::Mat x = gx;
    const cv::Mat y = gy;
    // NOLINTEND(performance-unnecessary-copy-initialization)
    amag.create(x.size(), CV_MAKETYPE(cv::DataType<MT>::type, x.channels()));
    const size_t width = static_cast<size_t>(x.cols) * static_cast<size_t>(x.channels());
    // by row, since the images may be parts of larger ones
    for (int row = 0; row < x.rows; ++row)
      AbsoluteMagnitude<GT, MT>::process(x.ptr<GT>(row), y.ptr<GT>(row), amag.ptr<MT>(row), width);
  }

  /// @brief Compute maximum magnitude from derivative max values.
  /// @param dm DerivativeMax containing maximum gradient values
  /// @param intensity Input intensity change (default: 1)
  /// @return Maximum possible magnitude of gradients that end at the limits of their type
  inline static MT max(const DerivativeMax<GT>& dm, GT intensity = 1) {
    const GT first = cv::saturate_cast<GT>(dm.max_1st * intensity);
    const GT second = cv::saturate_cast<GT>(dm.max_2nd * intensity);
    const GT third = cv::saturate_cast<GT>(dm.max_3rd * intensity);
    return std::max(AbsoluteMagnitude<GT, MT>::process(first, third),
                    AbsoluteMagnitude<GT, MT>::process(second, second));
  }

  /// @brief Get magnitude operator name.
  /// @return "amag"
  inline const std::string name() { return "amag"; }

  /// @brief Get norm type.
  /// @return NormType::NORM_L1
  inline static NormType normType() { return NormType::NORM_L1; }
};


}  // namespace lsfm
