//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file chain_stream.hpp
/// @brief The part of `LineStream` that does not depend on its floating-point type: the buffers of the frames, the
/// worker thread and the choice of the backend.

#pragma once

#include <gpu/backend.hpp>
#include <gpu/detail/device_frame.hpp>
#include <gpu/detail/line_chains.hpp>
#include <opencv2/core.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

namespace lsfm {
namespace detail {

/// @brief What the stream found in one frame.
struct StreamedChains {
  std::uint64_t number = 0;  ///< @brief The frame's number, from 0 on
  LineChains chains{};       ///< @brief The points, the chains and the segments
  BackendChoice choice{};    ///< @brief Where the frame was detected and why
  double milliseconds = 0;   ///< @brief The time from the call of `push` to the segments
};

/// @brief What the thread runs on a frame, so that a test can hold it up or let it fail.
struct ChainFinders {
  /// @brief The CPU form
  std::function<LineChains(const cv::Mat&, const ChainSettings&)> on_cpu = detect_line_chains;
  /// @brief The device form; none is a `DeviceLineChains` of the stream
  std::function<LineChains(DeviceFrame&, const ChainSettings&)> on_device{};
};

/// @brief Finds the line chains of frames on a thread of its own. Any thread may push or pop.
class ChainStream {
 public:
  /// @brief Start the thread.
  /// @param settings The settings of every frame.
  /// @param depth The most frames between `push` and `pop`.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the object.
  /// @param finders What finds the chains of a frame.
  /// @throws std::invalid_argument For what `check_chain_settings` and `check_threshold_order` refuse and for a depth
  /// below 1.
  ChainStream(const ChainSettings& settings,
              int depth,
              const BackendPolicy& policy,
              const BackendContext& context,
              ChainFinders finders = {});

  /// @brief Finish the frame in work, drop the others and end the thread.
  ~ChainStream();

  /// @brief The object owns a thread, so it is not copyable.
  ChainStream(const ChainStream&) = delete;

  /// @brief The object is not assignable, for the reason it is not copyable.
  /// @return The object assigned to; the function is deleted.
  ChainStream& operator=(const ChainStream&) = delete;

  /// @brief Take a frame, unless every buffer is taken.
  /// @param image The frame, which is copied.
  /// @return False when no buffer was free; nothing was taken then.
  /// @throws std::invalid_argument For what `check_detector_image` refuses.
  [[nodiscard]] bool push(const cv::Mat& image);

  /// @brief Wait for the oldest frame.
  /// @return What was found in it, or nothing when no frame is pending.
  [[nodiscard]] std::optional<StreamedChains> pop();

  /// @brief Whether the oldest frame is done.
  /// @return True when `pop` returns a frame without waiting.
  [[nodiscard]] bool ready() const;

  /// @brief How many frames were taken and not popped.
  /// @return The number, at most the depth.
  [[nodiscard]] int pending() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace detail
}  // namespace lsfm
