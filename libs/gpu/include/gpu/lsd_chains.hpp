//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lsd_chains.hpp
/// @brief A line segment detector that links edge pixels by local rules, on the CPU or on a CUDA device, as the backend
/// policy decides per image.

#pragma once

#include <gpu/backend.hpp>
#include <gpu/detail/chain_switch.hpp>
#include <gpu/detail/line_chains.hpp>
#include <lsd/lsd_base.hpp>
#include <opencv2/core.hpp>
#include <utility/value.hpp>

#include <string>

namespace lsfm {

/// @brief The operation name an `LsdChains` detector asks the policy about.
/// @return `lsd.chains`.
[[nodiscard]] std::string lsd_chains_operation();

/// @brief A line segment detector whose every rule reads a few neighboring pixels, so that a CUDA device can run it
/// from the image to the segments.
///
/// It takes the edges of an image as `LsdCC` does, links them into chains, and splits and fits the chains as `LsdCC`
/// does with no flags and no gap search. The linking is its own, so its segments are close to `LsdCC`'s and not the
/// same ones. The settings have the names, the meaning and the defaults of `LsdCC`'s.
///
/// Per image it asks the policy with the operation `lsd.chains` and the number of pixels. Both backends find the same
/// segments in the same order; the lines differ by the rounding of the fit, where the CPU code fuses no multiplication
/// and addition, as a build for baseline x86-64 does not. The CPU path uses OpenCV's threads (`cv::setNumThreads`), and
/// its result does not depend on their number. A region of a larger image runs on the CPU, which reads the pixels
/// around it, and so do an image with a side of no more than half the kernel's taps, where the borders would differ,
/// and one whose device run fails; `choice()` says why.
///
/// Only the segments leave the device, so there are no auxiliary images: `imageData()` is empty. An object is used by
/// one thread at a time.
///
/// @code{cpp}
/// lsfm::LsdChains<float> detector(lsfm::BackendPolicy::from_environment());
/// detector.detect(image);
/// const auto& segments = detector.lineSegments();
/// @endcode
/// @tparam FT The floating-point type of the lines, `float` or `double`. The fitted lines are
/// rounded to `float` for both.
template <class FT>
class LsdChains : public LsdBase<FT> {
 public:
  using LsdBase<FT>::detect;
  using LsdBase<FT>::clearData;  ///< Forgets the lines of the last image

  /// @brief Create a detector with the default settings that decides with the policy and this machine's context.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit LsdChains(const BackendPolicy& policy = BackendPolicy())
      : LsdChains(policy, BackendContext::detect(policy)) {}

  /// @brief Create a detector with the default settings that decides with a given context, which tests and the
  /// calibration use.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the detector.
  LsdChains(const BackendPolicy& policy, const BackendContext& context) : switch_(policy, context) { init(); }

  /// @brief Create a detector with settings; without a gap search there is no `max_gap` between them, as `LsdCC` has.
  /// @param th_low The lower threshold, see `thresholdLow`.
  /// @param th_high The upper threshold, see `thresholdHigh`.
  /// @param min_pix The fewest pixels, see `minPixels`.
  /// @param err_dist The error distance, see `distance`.
  /// @param policy What the caller asks for.
  /// @throws std::invalid_argument When a setting is out of its range.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  LsdChains(FT th_low, FT th_high, int min_pix = 10, FT err_dist = 2, const BackendPolicy& policy = BackendPolicy())
      : LsdChains(policy) {
    thresholdLow(th_low);
    thresholdHigh(th_high);
    minPixels(min_pix);
    distance(err_dist);
  }

  /// @brief The lower threshold.
  /// @return The gradient magnitude above which a pixel can be an edge, relative to the largest possible one.
  [[nodiscard]] FT thresholdLow() const { return static_cast<FT>(settings_.low); }

  /// @brief Set the lower threshold, the named value `nms_th_low`.
  /// @param threshold Above 0 and at most 1.
  /// @throws std::invalid_argument When it is out of range.
  void thresholdLow(FT threshold) { set(&detail::ChainSettings::low, static_cast<float>(threshold)); }

  /// @brief The upper threshold.
  /// @return The relative magnitude one pixel of a chain has to exceed.
  [[nodiscard]] FT thresholdHigh() const { return static_cast<FT>(settings_.high); }

  /// @brief Set the upper threshold, the named value `nms_th_high`.
  /// @param threshold Above 0 and at most 1. `detect` refuses one below the lower threshold.
  /// @throws std::invalid_argument When it is out of range.
  void thresholdHigh(FT threshold) { set(&detail::ChainSettings::high, static_cast<float>(threshold)); }

  /// @brief The fewest pixels of a segment.
  /// @return The number of pixels.
  [[nodiscard]] int minPixels() const { return settings_.min_pixels; }

  /// @brief Set the fewest pixels of a segment, the named value `edge_min_pixels`.
  /// @param pixels At least 2.
  /// @throws std::invalid_argument When it is below 2.
  void minPixels(int pixels) { set(&detail::ChainSettings::min_pixels, pixels); }

  /// @brief The error distance.
  /// @return The distance in pixels between an edge pixel and the chord above which a chain is split.
  [[nodiscard]] FT distance() const { return static_cast<FT>(settings_.error_distance); }

  /// @brief Set the error distance, the named value `split_error_distance`.
  /// @param pixels A finite distance above 0.
  /// @throws std::invalid_argument When it is not.
  void distance(FT pixels) { set(&detail::ChainSettings::error_distance, static_cast<float>(pixels)); }

  /// @brief The size of the Sobel kernel.
  /// @return The number of taps.
  [[nodiscard]] int kernelSize() const { return settings_.kernel_size; }

  /// @brief Set the size of the Sobel kernel, the named value `grad_kernel_size`.
  /// @param taps 3 or 5.
  /// @throws std::invalid_argument For another size.
  void kernelSize(int taps) { set(&detail::ChainSettings::kernel_size, taps); }

  /// @brief Find the line segments of an image.
  /// @param image The image, `CV_8UC1` with 1 to 32767 rows and columns.
  /// @throws std::invalid_argument For another image, and when the upper threshold is below the lower one. The detector
  /// then holds no lines.
  void detect(const cv::Mat& image) override {
    this->clearData();
    this->lineSegments_ = detail::to_line_segments<FT>(switch_.detect(image, settings_));
  }

  /// @brief The backend of the last `detect`.
  /// @return The CPU before the first call.
  [[nodiscard]] Backend backend() const { return choice().backend; }

  /// @brief The choice of the last `detect` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const { return switch_.choice(); }

 private:
  /// @brief Change one setting, or none when its new value is refused.
  /// @tparam T The setting's type.
  /// @param field The setting.
  /// @param value Its new value.
  template <class T>
  void set(T detail::ChainSettings::* field, T value) {
    detail::ChainSettings changed = settings_;
    changed.*field = value;
    detail::check_chain_settings(changed);
    settings_ = changed;
  }

  void init() {
    this->add(
        "nms_th_low",
        [this](const Value& v) {
          if (v.type()) thresholdLow(v.get<FT>());
          return Value(thresholdLow());
        },
        "Lower threshold.");
    this->add(
        "nms_th_high",
        [this](const Value& v) {
          if (v.type()) thresholdHigh(v.get<FT>());
          return Value(thresholdHigh());
        },
        "Upper threshold.");
    this->add(
        "edge_min_pixels",
        [this](const Value& v) {
          if (v.type()) minPixels(v.getInt());
          return Value(minPixels());
        },
        "Minimal number of support pixels for line segment.");
    this->add(
        "split_error_distance",
        [this](const Value& v) {
          if (v.type()) distance(v.get<FT>());
          return Value(distance());
        },
        "Maximum error distance before line segment is split.");
    this->add(
        "grad_kernel_size",
        [this](const Value& v) {
          if (v.type()) kernelSize(v.getInt());
          return Value(kernelSize());
        },
        "Kernel size of the Sobel derivative, 3 or 5.");
  }

  detail::ChainSettings settings_{};
  detail::ChainSwitch switch_;
};

}  // namespace lsfm
