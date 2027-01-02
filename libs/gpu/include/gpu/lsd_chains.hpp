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

#include <edge/edge_segment.hpp>
#include <edge/index.hpp>
#include <gpu/backend.hpp>
#include <gpu/detail/chain_switch.hpp>
#include <gpu/detail/line_chains.hpp>
#include <gpu/device_lines.hpp>
#include <gpu/device_view.hpp>
#include <lsd/lsd_base.hpp>
#include <lsd/lsd_cc.hpp>
#include <opencv2/core.hpp>
#include <utility/value.hpp>

#include <cstddef>
#include <string>
#include <utility>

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
/// It is an `LsdExt`, so `LineGraphBuilder` builds the line graph of its last detection, with the chains and the
/// gradient. The points and the chains are in host memory after `detect`. The gradient, which `imageData()` gives as
/// `gx` and `gy`, is copied from the device on the first request and is that of the last detection. An object is used
/// by one thread at a time.
///
/// @code{cpp}
/// lsfm::LsdChains<float> detector(lsfm::BackendPolicy::from_environment());
/// detector.detect(image);
/// const auto& segments = detector.lineSegments();
/// @endcode
/// @tparam FT The floating-point type of the lines, `float` or `double`. The fitted lines are
/// rounded to `float` for both.
template <class FT>
class LsdChains : public LsdExt<FT, Vec2, Vec2i> {
 public:
  using LsdExt<FT, Vec2, Vec2i>::detect;
  /// @brief The support points, the pixels of the chains.
  using PointVector = typename LsdExt<FT, Vec2, Vec2i>::PointVector;
  /// @brief The auxiliary images.
  using ImageData = typename LsdExt<FT, Vec2, Vec2i>::ImageData;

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
    keep(switch_.detect(image, settings_), image.cols);
  }

  /// @brief The same, with the work on the device on a stream, so that it runs beside work on other streams.
  /// @param image The image, as in `detect`.
  /// @param stream The stream the upload and the kernels run on, on the policy's device.
  /// @throws std::invalid_argument As `detect` does.
  void detect(const cv::Mat& image, DeviceStream stream) {
    this->clearData();
    keep(switch_.detect(image, settings_, stream), image.cols);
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
    keep(switch_.detect(image, settings_, stream), image.cols);
  }

  /// @brief Find what `detect` finds and leave it in device memory: gradient, edge map, points, chains and segments.
  ///
  /// Nothing but single counters is read back; the handle copies what is asked for. The detector then holds no lines
  /// of its own. Only the device can do this: there is no fallback to the CPU, and mode auto takes the device whatever
  /// the size of the image.
  /// @param image The image, as in `detect`.
  /// @param stream The stream the work runs on, on which the result becomes ready.
  /// @return The handle, whose memory stays until its last copy is destroyed.
  /// @throws std::invalid_argument As `detect` does.
  /// @throws std::runtime_error When the policy takes the CPU, with the reason, or a CUDA call fails.
  [[nodiscard]] DeviceLines detectToDevice(const cv::Mat& image, DeviceStream stream = {}) {
    this->clearData();
    return switch_.detect_to_device(image, settings_, stream);
  }

  /// @brief The same for an image that is on the policy's device.
  /// @param image The view, which is read on the stream.
  /// @param stream The stream the work runs on.
  /// @return The handle.
  /// @throws std::invalid_argument As `detect` does.
  /// @throws std::runtime_error As in the other overload.
  [[nodiscard]] DeviceLines detectToDevice(const DeviceImageView& image, DeviceStream stream = {}) {
    this->clearData();
    return switch_.detect_to_device(image, settings_, stream);
  }

  /// @brief The pixels of the chains, chain after chain, each from its head on.
  /// @return The points of the last image, which `lineSupportSegments()` and `segments()` index.
  [[nodiscard]] const PointVector& points() const override {
    if (points_.empty() && !found_.points.empty()) {
      points_.reserve(found_.points.size());
      for (const detail::ChainPoint& point : found_.points) points_.emplace_back(point.x, point.y);
    }
    return points_;
  }

  /// @brief The range of `points()` each line segment was fitted to, in the order of `lineSegments()`.
  /// @return The ranges; each runs from the segment's start point to its end point.
  [[nodiscard]] const EdgeSegmentVector& lineSupportSegments() const override {
    if (supports_.empty() && !found_.segments.empty()) {
      supports_.reserve(found_.segments.size());
      for (const detail::FittedRange& segment : found_.segments) supports_.push_back(as_segment(segment.range));
    }
    return supports_;
  }

  /// @brief The chains of linked edge pixels the segments were split from.
  /// @return The ranges of `points()`, by ascending first pixel in row-major order.
  [[nodiscard]] EdgeSegmentVector segments() const {
    EdgeSegmentVector chains;
    chains.reserve(found_.chains.size());
    for (const detail::PointRange& chain : found_.chains) chains.push_back(as_segment(chain));
    return chains;
  }

  /// @brief The pixels of `points()` as positions in the image in row-major order.
  /// @return One index per point.
  [[nodiscard]] const IndexVector& indexes() const override {
    if (indexes_.empty() && !found_.points.empty()) {
      indexes_.reserve(found_.points.size());
      for (const detail::ChainPoint& point : found_.points) {
        indexes_.push_back(static_cast<index_type>(point.y) * static_cast<index_type>(width_) +
                           static_cast<index_type>(point.x));
      }
    }
    return indexes_;
  }

  /// @brief The names of the auxiliary images.
  /// @return `gx` and `gy`.
  [[nodiscard]] const DataDescriptor& imageDataDescriptor() const override {
    static const DataDescriptor descriptor{{"gx", "Gradient in x direction"}, {"gy", "Gradient in y direction"}};
    return descriptor;
  }

  /// @brief The gradient of the last detection, the `CV_16S` Sobel derivatives the edges were found in.
  /// @return `gx` and `gy`; both are empty before a detection and for an image of fewer than three rows or columns.
  /// @throws cv::Exception When the gradient cannot be copied from the device.
  [[nodiscard]] const ImageData& imageData() const override {
    if (images_.empty()) {
      const detail::ChainGradient& gradient = switch_.gradient();
      images_ = ImageData{gradient.dx, gradient.dy};
    }
    return images_;
  }

  using LsdExt<FT, Vec2, Vec2i>::imageData;

  /// @brief Forget the lines, the points and the gradient of the last image.
  void clearData() override {
    LsdBase<FT>::clearData();
    found_ = detail::LineChains{};
    points_.clear();
    supports_.clear();
    indexes_.clear();
    images_.clear();
    switch_.forget();
  }

  /// @brief The backend of the last `detect`.
  /// @return The CPU before the first call.
  [[nodiscard]] Backend backend() const { return choice().backend; }

  /// @brief The choice of the last `detect` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const { return switch_.choice(); }

 private:
  /// @brief Keep what a detection found and give its line segments.
  /// @param found The points, the chains and the segments.
  /// @param width The width of the image, which the indexes of the points count with.
  void keep(detail::LineChains&& found, int width) {
    found_ = std::move(found);
    width_ = width;
    this->lineSegments_ = detail::to_line_segments<FT>(found_);
  }

  static EdgeSegment as_segment(const detail::PointRange& range) {
    return EdgeSegment(static_cast<std::size_t>(range.begin), static_cast<std::size_t>(range.end));
  }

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
  detail::LineChains found_{};
  int width_ = 0;
  mutable PointVector points_{};
  mutable EdgeSegmentVector supports_{};
  mutable IndexVector indexes_{};
  mutable ImageData images_{};
};

}  // namespace lsfm
