//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file rcmg.hpp
/// @brief Robust Colour Morphological Gradient (RCMG) edge detector.
///
/// The Gradient<> interface, options and lazy direction of the operator that
/// morphological_gradient.hpp computes.
/// @see A.N. Evans and X.U. Liu, "A Morphological Gradient Approach to Color
///      Edge Detection", IEEE Trans. Image Processing, 15(6), pp. 1454-1463, 2006.

#pragma once

#include <imgproc/gradient.hpp>
#include <imgproc/morphological_gradient.hpp>
#include <utility/check.hpp>

#include <algorithm>

namespace lsfm {

namespace detail {

/// @brief Window size RCMGradient uses for the size asked for.
///
/// Time grows with the fourth power of the size for color images, and memory
/// with its square for every column, so a large window does not return.
/// @param mask Window size asked for.
/// @return The size, 3 for any smaller one.
/// @throws cv::Exception If the size is above 15.
inline int checkMaskSize(int mask) { return checkBetween("grad_mask_size", std::max(mask, 3), 3, 15); }

/// @brief Refuse a window and a number of pairs to reject that take too long on color images.
///
/// Every rejected pair is another search over all pairs of the window. The
/// searches of one window compare at most 2^17 pairs, which is every number of
/// rejected pairs up to a size of 9, and 4 pairs at a size of 15.
/// @param mask Window size, from 3 to 15.
/// @param rejection Number of pairs to reject. At most half the pixels count.
/// @throws cv::Exception If the searches would compare more pairs.
inline void checkColorRejection(int mask, int rejection) {
  const int pixels = mask * mask;
  const int most = (1 << 17) / (pixels * (pixels - 1) / 2) - 1;
  if (std::clamp(rejection, 0, pixels / 2 - 1) > most)
    CV_Error(cv::Error::StsOutOfRange,
             cv::format("grad_rejection must be at most %d for a grad_mask_size of %d, not %d", most, mask, rejection));
}

}  // namespace detail

/// @brief Robust Colour Morphological Gradient (RCMG) edge detector.
///
/// Computes edges in multi-channel images using the morphological gradient
/// approach: the magnitude is the largest distance between two pixels of a
/// sliding window, after the s pairs of pixels that are furthest apart in
/// color space are removed to suppress noise.
/// The gradient direction is that of the line through the two pixels. It has
/// no sign, because no color comes before another: gx is never negative.
/// @tparam IT Input image type (e.g., uchar).
/// @tparam channels Number of color channels (default: 3 for RGB/BGR).
/// @tparam GT Gradient component type (default: short).
/// @tparam MT Magnitude type (default: int for storing squared norms).
/// @tparam DT Direction type (default: float).
/// @tparam DO Direction operator type (default: Direction<GT, DT>).
template <class IT = uchar,
          int channels = 3,
          class GT = short,
          class MT = int,
          class DT = float,
          class DO = Direction<GT, DT>>
class RCMGradient : public Gradient<IT, GT, MT, DT> {
  int mask_;  ///< @brief Window size (e.g., 3 for 3x3).
  int s_;     ///< @brief Number of vector pairs to reject.
  int norm_;  ///< @brief Norm type (cv::NORM_L1, cv::NORM_L2, cv::NORM_L2SQR).

  cv::Mat_<MT> mag_;  ///< @brief Computed magnitude image.
  cv::Mat_<GT> gx_;   ///< @brief Computed X-gradient image.
  cv::Mat_<GT> gy_;   ///< @brief Computed Y-gradient image.

  mutable cv::Mat_<DT> dir_;  ///< @brief Computed direction image (lazy).
  mutable bool dir_done_;     ///< @brief Direction computation flag.

  detail::MorphologicalGradient<IT, channels, GT, MT> core_;  ///< @brief Computes the images.

 public:
  /// @brief Input image pixel type.
  typedef IT img_type;
  /// @brief Gradient component type.
  typedef GT grad_type;
  /// @brief Magnitude type.
  typedef MT mag_type;
  /// @brief Direction type.
  typedef DT dir_type;

  /// @brief Range type for gradient values.
  typedef Range<GT> GradientRange;
  /// @brief Range type for magnitude values.
  typedef Range<MT> MagnitudeRange;
  /// @brief Range type for direction values.
  typedef Range<DT> DirectionRange;

  /// @brief Construct an RCMG gradient operator.
  /// @param mask Window size for computing differences (default: 3, meaning 3x3; at most 15).
  /// @param s Number of vector pairs to reject for noise reduction (default: 0).
  /// @param cn Norm type: cv::NORM_L1, cv::NORM_L2, cv::NORM_L2SQR (default: L2SQR).
  /// @param int_lower Lower bound of input intensity range.
  /// @param int_upper Upper bound of input intensity range.
  /// @throws cv::Exception If mask is above 15.
  RCMGradient(int mask = 3,
              int s = 0,
              int cn = cv::NORM_L2SQR,
              IT int_lower = std::numeric_limits<IT>::lowest(),
              IT int_upper = std::numeric_limits<IT>::max())
      : Gradient<IT, GT, MT, DT>(int_lower, int_upper),
        mask_(detail::checkMaskSize(mask)),
        s_(s),
        norm_(cn),
        mag_(),
        gx_(),
        gy_(),
        dir_(),
        dir_done_(false),
        core_() {
    this->add("grad_mask_size",
              std::bind(&RCMGradient<IT, channels, GT, MT, DT, DO>::maskSize, this, std::placeholders::_1),
              "Window size for differences.");
    this->add("grad_rejection",
              std::bind(&RCMGradient<IT, channels, GT, MT, DT, DO>::rejection, this, std::placeholders::_1),
              "Vector rejection for noise compensation.");
    this->add("grad_color_norm",
              std::bind(&RCMGradient<IT, channels, GT, MT, DT, DO>::colorNorm, this, std::placeholders::_1),
              "Norm type: L1 or L2.");
  }

  /// @brief Get or set the window (mask) size.
  /// @param ms Optional new mask size, at most 15; below 3 means 3.
  /// @return Current mask size.
  /// @throws cv::Exception If the new size is above 15; the old one then stays.
  Value maskSize(const Value& ms = Value::NAV()) {
    if (ms.type()) mask_ = detail::checkMaskSize(ms.getInt());
    return mask_;
  }

  /// @brief Get or set the number of rejected vector pairs.
  /// @param r Optional new rejection count.
  /// @return Current rejection count.
  Value rejection(const Value& r = Value::NAV()) {
    if (r.type()) s_ = r;
    return s_;
  }

  /// @brief Get or set the color norm type.
  /// @param nt Optional new norm type (cv::NORM_L1, cv::NORM_L2, cv::NORM_L2SQR).
  /// @return Current norm type.
  Value colorNorm(const Value& nt = Value::NAV()) {
    if (nt.type()) norm_ = nt;
    return norm_;
  }


  /// @brief Process an image to compute RCMG edge gradients.
  ///
  /// Computes gradient magnitude and components using the morphological
  /// gradient algorithm. Results can be retrieved using magnitude(), gx(), gy().
  /// They are 0 in the margin where the window would leave the image: (mask - 1) / 2
  /// pixels at the left and top, mask / 2 at the right and bottom.
  /// At least one pair is kept, however large the number of pairs to reject is.
  /// @param img Input multi-channel image.
  /// @throws cv::Exception If the mask and the rejection together take too many comparisons: more than
  ///     4 rejected pairs at a mask of 15, 8 at 13 and 17 at 11. Smaller masks take any number.
  void process(const cv::Mat& img) {
    detail::checkColorRejection(mask_, s_);
    dir_done_ = false;
    core_.compute(img, mag_, gx_, gy_, mask_, s_, norm_);
  }

  /// @brief Process image and retrieve gradient components and magnitude.
  /// @param img Input multi-channel image.
  /// @param gx Output X-gradient image.
  /// @param gy Output Y-gradient image.
  /// @param mag Output magnitude image.
  inline void process(const cv::Mat& img, cv::Mat& gx, cv::Mat& gy, cv::Mat& mag) {
    process(img);
    directionals(gx, gy);
    mag = magnitude();
  }

  /// @brief Process image and retrieve all gradient outputs.
  /// @param img Input multi-channel image.
  /// @param gx Output X-gradient image.
  /// @param gy Output Y-gradient image.
  /// @param mag Output magnitude image.
  /// @param dir Output direction image.
  inline void process(const cv::Mat& img, cv::Mat& gx, cv::Mat& gy, cv::Mat& mag, cv::Mat& dir) {
    process(img);
    directionals(gx, gy);
    mag = magnitude();
    dir = direction();
  }

  /// @brief Get both gradient components.
  /// @param gx X-gradient image reference.
  /// @param gy Y-gradient image reference.
  void directionals(cv::Mat& gx, cv::Mat& gy) const {
    gx = gx_;
    gy = gy_;
  }

  /// @brief Get X-gradient image.
  /// @return X-gradient component image.
  cv::Mat gx() const { return gx_; }

  /// @brief Get Y-gradient image.
  /// @return Y-gradient component image.
  cv::Mat gy() const { return gy_; }

  /// @brief Get gradient value range.
  /// @return Range of possible gradient component values.
  GradientRange gradientRange() const { return GradientRange(static_cast<GT>(-mask_), static_cast<GT>(mask_)); }

  /// @brief Get gradient magnitude image.
  /// @return Magnitude image.
  cv::Mat magnitude() const { return mag_; }

  /// @brief Check if direction has been computed.
  /// @return True if direction() has been called, false otherwise.
  inline bool isDirectionDone() const { return dir_done_; }

  /// @brief Get gradient direction image.
  ///
  /// Direction is computed lazily on first access.
  /// @return Direction image in range determined by DO::range().
  cv::Mat direction() const {
    if (!dir_done_) {
      DO::process(gx_, gy_, dir_);
      dir_done_ = true;
    }
    return dir_;
  }

  /// @brief Get direction value range.
  /// @return Range of direction values.
  DirectionRange directionRange() const { return DO::range(); }

  /// @brief Get magnitude value range.
  /// @return Range of possible magnitude values.
  MagnitudeRange magnitudeRange() const {
    return MagnitudeRange(0, static_cast<MT>(norm(cv::Vec<IT, channels>::all(this->intRange_.upper), norm_)));
  }


  /// @brief Get the name of this gradient operator.
  /// @return String "rcmg".
  inline std::string name() const { return "rcmg"; }

 private:
  /// @brief Compute norm of a cv::Matx for magnitude range computation.
  /// @tparam T Element type.
  /// @tparam m Number of rows.
  /// @tparam n Number of columns.
  /// @param M Matrix to measure.
  /// @param normType cv::NORM_* type.
  /// @return The norm.
  template <typename T, int m, int n>
  static inline double norm(const cv::Matx<T, m, n>& M, int normType) {
    return normType == cv::NORM_INF
               ? static_cast<double>(cv::normInf<T, typename cv::DataType<T>::work_type>(M.val, m * n))
           : normType == cv::NORM_L1
               ? static_cast<double>(cv::normL1<T, typename cv::DataType<T>::work_type>(M.val, m * n))
           : normType == cv::NORM_L2SQR
               ? static_cast<double>(cv::normL2Sqr<T, typename cv::DataType<T>::work_type>(M.val, m * n))
               : std::sqrt(static_cast<double>(cv::normL2Sqr<T, typename cv::DataType<T>::work_type>(M.val, m * n)));
  }
};

/// @brief Single-channel specialization of RCMG gradient operator.
///
/// Specialized implementation of the RCMG algorithm for grayscale images.
/// Uses scalar intensity differences instead of vector color differences, so
/// the norm type has no effect.
/// @tparam IT Input image type (e.g., uchar).
/// @tparam GT Gradient component type (default: short).
/// @tparam MT Magnitude type (default: int).
/// @tparam DT Direction type (default: float).
/// @tparam DO Direction operator type.
template <class IT, class GT, class MT, class DT, class DO>
class RCMGradient<IT, 1, GT, MT, DT, DO> : public Gradient<IT, GT, MT, DT> {
  int mask_;  ///< @brief Window size.
  int s_;     ///< @brief Number of pairs to reject.
  int norm_;  ///< @brief Norm type.

  cv::Mat_<MT> mag_;  ///< @brief Computed magnitude image.
  cv::Mat_<GT> gx_;   ///< @brief Computed X-gradient image.
  cv::Mat_<GT> gy_;   ///< @brief Computed Y-gradient image.

  mutable cv::Mat_<DT> dir_;  ///< @brief Computed direction image (lazy).
  mutable bool dir_done_;     ///< @brief Direction computation flag.

  detail::MorphologicalGradient<IT, 1, GT, MT> core_;  ///< @brief Computes the images.

 public:
  /// @brief Input image pixel type.
  typedef IT img_type;
  /// @brief Gradient component type.
  typedef GT grad_type;
  /// @brief Magnitude type.
  typedef MT mag_type;
  /// @brief Direction type.
  typedef DT dir_type;

  /// @brief Range type for gradient values.
  typedef Range<GT> GradientRange;
  /// @brief Range type for magnitude values.
  typedef Range<MT> MagnitudeRange;
  /// @brief Range type for direction values.
  typedef Range<DT> DirectionRange;

  /// @brief Construct a single-channel RCMG gradient operator.
  /// @param mask Window size for computing differences (default: 3; at most 15).
  /// @param s Number of pairs to reject for noise reduction (default: 0).
  /// @param nt Norm type (default: cv::NORM_L2SQR).
  /// @param int_lower Lower bound of input intensity range.
  /// @param int_upper Upper bound of input intensity range.
  /// @throws cv::Exception If mask is above 15.
  RCMGradient(int mask = 3,
              int s = 0,
              int nt = cv::NORM_L2SQR,
              IT int_lower = std::numeric_limits<IT>::lowest(),
              IT int_upper = std::numeric_limits<IT>::max())
      : Gradient<IT, GT, MT, DT>(int_lower, int_upper),
        mask_(detail::checkMaskSize(mask)),
        s_(s),
        norm_(nt),
        mag_(),
        gx_(),
        gy_(),
        dir_(),
        dir_done_(false),
        core_() {
    this->add("grad_mask_size", std::bind(&RCMGradient<IT, 1, GT, MT, DT, DO>::maskSize, this, std::placeholders::_1),
              "Window size for differences.");
    this->add("grad_rejection", std::bind(&RCMGradient<IT, 1, GT, MT, DT, DO>::rejection, this, std::placeholders::_1),
              "Vector rejection for noise compensation.");
    this->add("grad_norm_type",
              std::bind(&RCMGradient<IT, 1, GT, MT, DT, DO>::normTypeOption, this, std::placeholders::_1),
              "Norm type: L1 or L2.");
  }

  /// @brief Get or set the window (mask) size.
  /// @param ms Optional new mask size, at most 15; below 3 means 3.
  /// @return Current mask size.
  /// @throws cv::Exception If the new size is above 15; the old one then stays.
  Value maskSize(const Value& ms = Value::NAV()) {
    if (ms.type()) mask_ = detail::checkMaskSize(ms.getInt());
    return mask_;
  }

  /// @brief Get or set the number of rejected vector pairs.
  /// @param r Optional new rejection count.
  /// @return Current rejection count.
  Value rejection(const Value& r = Value::NAV()) {
    if (r.type()) s_ = r;
    return s_;
  }

  /// @brief Get or set the norm type.
  /// @param nt Optional new norm type (cv::NORM_L1, cv::NORM_L2, cv::NORM_L2SQR).
  /// @return Current norm type.
  Value normTypeOption(const Value& nt = Value::NAV()) {
    if (nt.type()) norm_ = nt;
    return norm_;
  }


  /// @brief Process an image to compute RCMG edge gradients.
  ///
  /// The results are 0 in the margin where the window would leave the image:
  /// (mask - 1) / 2 pixels at the left and top, mask / 2 at the right and bottom.
  /// At least one pair is kept, however large the number of pairs to reject is.
  /// @param img Input single-channel image.
  void process(const cv::Mat& img) {
    dir_done_ = false;
    core_.compute(img, mag_, gx_, gy_, mask_, s_, norm_);
  }

  /// @brief Process image and retrieve gradient components and magnitude.
  /// @param img Input single-channel image.
  /// @param gx Output X-gradient image.
  /// @param gy Output Y-gradient image.
  /// @param mag Output magnitude image.
  inline void process(const cv::Mat& img, cv::Mat& gx, cv::Mat& gy, cv::Mat& mag) {
    process(img);
    directionals(gx, gy);
    mag = magnitude();
  }

  /// @brief Process image and retrieve all gradient outputs.
  /// @param img Input single-channel image.
  /// @param gx Output X-gradient image.
  /// @param gy Output Y-gradient image.
  /// @param mag Output magnitude image.
  /// @param dir Output direction image.
  inline void process(const cv::Mat& img, cv::Mat& gx, cv::Mat& gy, cv::Mat& mag, cv::Mat& dir) {
    process(img);
    directionals(gx, gy);
    mag = magnitude();
    dir = direction();
  }

  /// @brief Get both gradient components.
  /// @param gx X-gradient image reference.
  /// @param gy Y-gradient image reference.
  void directionals(cv::Mat& gx, cv::Mat& gy) const {
    gx = gx_;
    gy = gy_;
  }

  /// @brief Get X-gradient image.
  /// @return X-gradient component image.
  cv::Mat gx() const { return gx_; }

  /// @brief Get Y-gradient image.
  /// @return Y-gradient component image.
  cv::Mat gy() const { return gy_; }

  /// @brief Get gradient value range.
  /// @return Range of possible gradient component values.
  GradientRange gradientRange() const { return GradientRange(static_cast<GT>(-mask_), static_cast<GT>(mask_)); }

  /// @brief Get gradient magnitude image.
  /// @return Magnitude image.
  cv::Mat magnitude() const { return mag_; }

  /// @brief Check if direction has been computed.
  /// @return True if direction() has been called, false otherwise.
  inline bool isDirectionDone() const { return dir_done_; }

  /// @brief Get gradient direction image.
  /// @return Direction image in range determined by DO::range().
  cv::Mat direction() const {
    if (!dir_done_) {
      DO::process(gx_, gy_, dir_);
      dir_done_ = true;
    }
    return dir_;
  }

  /// @brief Get direction value range.
  /// @return Range of direction values.
  DirectionRange directionRange() const { return DO::range(); }

  /// @brief Get magnitude value range.
  /// @return Range of possible magnitude values.
  MagnitudeRange magnitudeRange() const { return MagnitudeRange(0, this->intRange_.upper); }


  /// @brief Get the name of this gradient operator.
  /// @return String "rcmg".
  inline std::string name() const { return "rcmg"; }
};
}  // namespace lsfm
