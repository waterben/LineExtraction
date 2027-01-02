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
#include <gpu/device_view.hpp>
#include <lsd/lsd_base.hpp>
#include <lsd/lsd_cc.hpp>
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
/// does. The linking is its own, with a gap search and a corner rule of its own, so its segments are close to `LsdCC`'s
/// and not the same ones. The settings have the names, the meaning and the defaults of `LsdCC`'s. Of the flags it knows
/// `CC_CORNER_RULE`.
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

  /// @brief Create a detector with settings, in the order of `LsdCC`'s.
  /// @param th_low The lower threshold, see `thresholdLow`.
  /// @param th_high The upper threshold, see `thresholdHigh`.
  /// @param min_pix The fewest pixels, see `minPixels`.
  /// @param max_gap The largest gap, see `maxGap`.
  /// @param err_dist The error distance, see `distance`.
  /// @param line_flags The flags, see `flags`.
  /// @param policy What the caller asks for.
  /// @throws std::invalid_argument When a setting is out of its range.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  LsdChains(FT th_low,
            FT th_high,
            int min_pix = 10,
            int max_gap = 0,
            FT err_dist = 2,
            int line_flags = 0,
            const BackendPolicy& policy = BackendPolicy())
      : LsdChains(policy) {
    thresholdLow(th_low);
    thresholdHigh(th_high);
    minPixels(min_pix);
    maxGap(max_gap);
    distance(err_dist);
    flags(line_flags);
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

  /// @brief The largest gap.
  /// @return The most missing pixels over which two chains are joined; 0 for no gap search.
  [[nodiscard]] int maxGap() const { return settings_.max_gap; }

  /// @brief Set the largest gap, the named value `edge_max_gap`.
  ///
  /// The last pixel of a chain looks this far on in its direction for the first pixel of another chain that has the
  /// same direction, and both become one chain.
  /// @param pixels 0 to 32767.
  /// @throws std::invalid_argument When it is out of range.
  void maxGap(int pixels) { set(&detail::ChainSettings::max_gap, pixels); }

  /// @brief The error distance.
  /// @return The distance in pixels between an edge pixel and the chord above which a chain is split.
  [[nodiscard]] FT distance() const { return static_cast<FT>(settings_.error_distance); }

  /// @brief Set the error distance, the named value `split_error_distance`.
  /// @param pixels A finite distance of at least 0.
  /// @throws std::invalid_argument When it is not.
  void distance(FT pixels) { set(&detail::ChainSettings::error_distance, static_cast<float>(pixels)); }

  /// @brief The flags.
  /// @return `CC_CORNER_RULE` or 0.
  [[nodiscard]] int flags() const { return settings_.corner_rule ? CC_CORNER_RULE : 0; }

  /// @brief Set the flags, the named value `line_flags`.
  /// @param line_flags `CC_CORNER_RULE`, which cuts a chain where it turns sharply, or 0. The other flags of `LsdCC`
  /// change how it walks along an edge; here they gained no accuracy and do not exist.
  /// @throws std::invalid_argument For any other flag.
  void flags(int line_flags) {
    detail::check_chain_flags(line_flags);
    set(&detail::ChainSettings::corner_rule, (line_flags & CC_CORNER_RULE) != 0);
  }

  /// @brief The size of the Sobel kernel.
  /// @return The number of taps.
  [[nodiscard]] int kernelSize() const { return settings_.kernel_size; }

  /// @brief Set the size of the Sobel kernel, the named value `grad_kernel_size`.
  /// @param taps 3, 5 or 7.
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

  /// @brief The same, with the work on the device on a stream, so that it runs beside work on other streams.
  /// @param image The image, as in `detect`.
  /// @param stream The stream the upload and the kernels run on, on the policy's device.
  /// @throws std::invalid_argument As `detect` does.
  void detect(const cv::Mat& image, DeviceStream stream) {
    this->clearData();
    this->lineSegments_ = detail::to_line_segments<FT>(switch_.detect(image, settings_, stream));
  }

  /// @brief Find the line segments of an image that is on the policy's device, without copying it to the host.
  ///
  /// The segments are those `detect` finds in the same pixels. In mode auto the device is taken whatever the size of
  /// the image. Where the policy takes the CPU, or the device fails, the image is copied to the host first.
  /// @param image A view of a `CV_8UC1` image with 1 to 32767 rows and columns, which is read on the stream.
  /// @param stream The stream the work runs on; the call returns when it is done.
  /// @throws std::invalid_argument For a view of another image, or of memory not on the policy's device, and when the
  /// upper threshold is below the lower one. The detector then holds no lines.
  /// @throws cv::Exception When the image cannot be copied to the host for the CPU.
  void detect(const DeviceImageView& image, DeviceStream stream = {}) {
    this->clearData();
    this->lineSegments_ = detail::to_line_segments<FT>(switch_.detect(image, settings_, stream));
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
    this->template addOwned<LsdChains>(
        "nms_th_low",
        [](LsdChains& self, const Value& v) {
          if (v.type()) self.thresholdLow(v.get<FT>());
          return Value(self.thresholdLow());
        },
        "Lower threshold.");
    this->template addOwned<LsdChains>(
        "nms_th_high",
        [](LsdChains& self, const Value& v) {
          if (v.type()) self.thresholdHigh(v.get<FT>());
          return Value(self.thresholdHigh());
        },
        "Upper threshold.");
    this->template addOwned<LsdChains>(
        "edge_min_pixels",
        [](LsdChains& self, const Value& v) {
          if (v.type()) self.minPixels(v.getInt());
          return Value(self.minPixels());
        },
        "Minimal number of support pixels for line segment.");
    this->template addOwned<LsdChains>(
        "edge_max_gap",
        [](LsdChains& self, const Value& v) {
          if (v.type()) self.maxGap(v.getInt());
          return Value(self.maxGap());
        },
        "Maximum pixel number of gaps.");
    this->template addOwned<LsdChains>(
        "split_error_distance",
        [](LsdChains& self, const Value& v) {
          if (v.type()) self.distance(v.get<FT>());
          return Value(self.distance());
        },
        "Maximum error distance before line segment is split.");
    this->template addOwned<LsdChains>(
        "line_flags",
        [](LsdChains& self, const Value& v) {
          if (v.type()) self.flags(v.getInt());
          return Value(self.flags());
        },
        "Flags for line detector: 0 - none, 2 - corner rule.");
    this->template addOwned<LsdChains>(
        "grad_kernel_size",
        [](LsdChains& self, const Value& v) {
          if (v.type()) self.kernelSize(v.getInt());
          return Value(self.kernelSize());
        },
        "Kernel size of the Sobel derivative, 3, 5 or 7.");
  }

  detail::ChainSettings settings_{};
  detail::ChainSwitch switch_;
};

}  // namespace lsfm
