//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_stream.hpp
/// @brief Line segment detection for a camera: frames go in, a thread detects them with `LsdChains`' algorithm on the
/// CPU or on a CUDA device, and the segments come out in the same order, with their LBD descriptors where asked for.

#pragma once

#include <geometry/line.hpp>
#include <gpu/backend.hpp>
#include <gpu/detail/chain_stream.hpp>
#include <gpu/detail/chain_switch.hpp>
#include <gpu/detail/line_chains.hpp>
#include <gpu/device_view.hpp>
#include <gpu/lbd.hpp>
#include <lsd/lsd_cc.hpp>
#include <opencv2/core.hpp>

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace lsfm {

/// @brief The settings of a `LineStream`. All but `depth` and `descriptors` are the named values of `LsdChains`,
/// with its defaults.
struct LineStreamSettings {
  float nms_th_low = 0.004F;         ///< @brief The lower threshold of the gradient magnitude, above 0 and at most 1
  float nms_th_high = 0.012F;        ///< @brief The upper threshold, in the same range and not below the lower one
  int edge_min_pixels = 10;          ///< @brief The fewest pixels of a segment, at least 2
  int edge_max_gap = 0;              ///< @brief The most missing pixels over which chains are joined, 0 to 32767
  float split_error_distance = 2.F;  ///< @brief The distance in pixels above which a chain is split, 0 or more
  int line_flags = 0;                ///< @brief `CC_CORNER_RULE` or 0, see `LsdChains::flags`
  int grad_kernel_size = 3;          ///< @brief The taps of the Sobel kernel, 3, 5 or 7
  int depth = 2;                     ///< @brief The most frames between `push` and `pop`, at least 1
  std::optional<LbdSpec> descriptors{};  ///< @brief The LBD descriptor of every segment, or nothing to compute none
};

/// @brief The line segments of one frame of a `LineStream`.
/// @tparam FT The floating-point type of the lines.
template <class FT>
struct StreamedLines {
  std::uint64_t frame = 0;                  ///< @brief The number of the frame, from 0 on, as `push` took them
  std::vector<LineSegment<FT>> segments{};  ///< @brief What `LsdChains` finds in the frame
  BackendChoice choice{};                   ///< @brief Where the frame was detected and why
  /// @brief One descriptor per segment as a row of `CV_32FC1`, where the settings ask for them; else empty with no
  /// columns
  cv::Mat descriptors{};
  BackendChoice descriptor_choice{};  ///< @brief Where the descriptors were computed and why; no reason without them
  double milliseconds = 0;            ///< @brief The time from the call of `push` to the segments and the descriptors
};

/// @brief Detects the line segments of one frame after the other in the background.
///
/// `push` copies a frame and returns; a thread of the stream detects it; `pop` waits for the oldest frame and gives its
/// segments. They are those of `LsdChains` with the same settings, and each frame's backend is chosen as that detector
/// does, with the operation `lsd.chains`. On a CUDA device the upload of a frame runs beside the detection of the one
/// before it. The buffers are kept from frame to frame of one size.
///
/// With `descriptors` in the settings a result also has the LBD descriptor of each segment, the one `SwitchedLbd` gives
/// for it and the Sobel derivatives of the frame. A frame detected on a device is described there, from the segments
/// and the derivatives that are in its memory already; one detected on the CPU is described where the policy sends the
/// operation of `SwitchedLbd`.
///
/// The stream holds `depth` frames from `push` to `pop`. When it is full, `push` takes nothing and returns false: a
/// caller that follows a camera drops the frame, one that reads a file pops first. Depth 2 keeps the thread busy; more
/// frames only wait longer.
///
/// Any thread may push or pop, also while another one waits in `pop`. Where a frame goes to a device, `push` makes that
/// device the calling thread's current one, as the other classes of this library do.
///
/// @code{cpp}
/// lsfm::LineStreamSettings settings;
/// lsfm::LineStream<float> stream(settings, lsfm::BackendPolicy::from_environment());
/// while (camera.read(frame)) {
///   if (!stream.push(frame)) ++dropped;
///   while (stream.ready()) use(*stream.pop());
/// }
/// while (const auto lines = stream.pop()) use(*lines);
/// @endcode
/// @tparam FT The floating-point type of the lines, `float` or `double`. The lines are fitted in `float`.
template <class FT>
class LineStream {
 public:
  /// @brief Create a stream that decides with the policy and this machine's context.
  /// @param settings The settings of every frame.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::invalid_argument When a setting is out of its range.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit LineStream(const LineStreamSettings& settings = LineStreamSettings(),
                      const BackendPolicy& policy = BackendPolicy())
      : LineStream(settings, policy, BackendContext::detect(policy)) {}

  /// @brief Create a stream that decides with a given context, which tests use.
  /// @param settings The settings of every frame.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the stream.
  /// @throws std::invalid_argument When a setting is out of its range.
  LineStream(const LineStreamSettings& settings, const BackendPolicy& policy, const BackendContext& context)
      : stream_(chain_settings(settings), settings.depth, settings.descriptors, policy, context) {}

  /// @brief Copy a frame and have it detected, unless the stream is full.
  /// @param frame The frame, `CV_8UC1` with 1 to 32767 rows and columns. It may change once the call returns. A region
  /// of a larger image is detected as an image of its own.
  /// @return False when `depth` frames are pending; the frame was not taken then and gets no number.
  /// @throws std::invalid_argument For another image, which is not taken either.
  [[nodiscard]] bool push(const cv::Mat& frame) { return stream_.push(frame); }

  /// @brief Take a frame that is on the policy's device and have it detected, unless the stream is full.
  ///
  /// The frame is copied on the device, on `stream`, so work queued on that stream after the call may change it. It is
  /// not copied to the host unless the policy takes the CPU, and mode auto takes the device whatever its size.
  /// @param frame A view of a `CV_8UC1` image with 1 to 32767 rows and columns.
  /// @param stream The stream the frame is read on, on the frame's device.
  /// @return False when `depth` frames are pending; the frame was not taken then and gets no number.
  /// @throws std::invalid_argument For a view of another image or of memory not on the policy's device.
  /// @throws cv::Exception When the frame cannot be copied.
  [[nodiscard]] bool push(const DeviceImageView& frame, DeviceStream stream = {}) {
    return stream_.push(frame, stream);
  }

  /// @brief Wait for the oldest frame and give what was found in it.
  /// @return The segments, or nothing at once when no frame is pending.
  /// @throws std::exception What the CPU path threw for this frame, such as `std::bad_alloc`; the frame is then gone.
  /// A device that fails throws nothing: the frame is detected on the CPU, and the reason says so.
  [[nodiscard]] std::optional<StreamedLines<FT>> pop() {
    std::optional<detail::StreamedChains> found = stream_.pop();
    if (!found) return std::nullopt;
    return StreamedLines<FT>{found->number,
                             detail::to_line_segments<FT>(found->chains),
                             std::move(found->choice),
                             std::move(found->descriptors),
                             std::move(found->descriptor_choice),
                             found->milliseconds};
  }

  /// @brief Whether the oldest frame is done.
  /// @return True when `pop` returns a frame without waiting.
  [[nodiscard]] bool ready() const { return stream_.ready(); }

  /// @brief How many frames were taken and not popped.
  /// @return The number, at most the depth.
  [[nodiscard]] int pending() const { return stream_.pending(); }

 private:
  static detail::ChainSettings chain_settings(const LineStreamSettings& settings) {
    detail::check_chain_flags(settings.line_flags);
    detail::ChainSettings chains;
    chains.low = settings.nms_th_low;
    chains.high = settings.nms_th_high;
    chains.min_pixels = settings.edge_min_pixels;
    chains.error_distance = settings.split_error_distance;
    chains.kernel_size = settings.grad_kernel_size;
    chains.max_gap = settings.edge_max_gap;
    chains.corner_rule = (settings.line_flags & CC_CORNER_RULE) != 0;
    return chains;
  }

  detail::ChainStream stream_;
};

}  // namespace lsfm
