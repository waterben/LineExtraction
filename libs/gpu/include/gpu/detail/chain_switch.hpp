//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file chain_switch.hpp
/// @brief The part of `LsdChains` that does not depend on its floating-point type: the choice of the backend, the
/// device state and the last result.

#pragma once

#include <gpu/backend.hpp>
#include <gpu/detail/line_chains.hpp>
#include <opencv2/core.hpp>

#include <exception>
#include <memory>

namespace lsfm {
namespace detail {

/// @brief Refuse settings the line chains cannot be found with.
/// @param settings The settings; that the upper threshold is not below the lower one is not checked.
/// @throws std::invalid_argument When a threshold is outside (0, 1], `min_pixels` is below 2, `max_gap` is
/// outside 0 to 32767, `error_distance` is not a positive finite number, or `is_chain_kernel` is false for
/// `kernel_size`.
void check_chain_settings(const ChainSettings& settings);

/// @brief Refuse flags of `LsdCC` the line chains do not know.
/// @param flags The flags.
/// @throws std::invalid_argument For any flag but `CC_CORNER_RULE`.
void check_chain_flags(int flags);

/// @brief Refuse settings whose thresholds are in the wrong order.
/// @param settings The settings.
/// @throws std::invalid_argument When the upper threshold is below the lower one.
void check_threshold_order(const ChainSettings& settings);

/// @brief Refuse an image the line chains cannot be found in.
/// @param image The image.
/// @throws std::invalid_argument When it is empty, not `CV_8UC1`, not 2-D or longer than 32767 pixels on a side.
void check_detector_image(const cv::Mat& image);

/// @brief Choose the backend of an image, before the device is tried.
/// @param image The image.
/// @param settings The settings.
/// @param policy What the caller asks for.
/// @param context What the machine offers.
/// @return The backend and the reason for it.
[[nodiscard]] BackendChoice choose_chain_backend(const cv::Mat& image,
                                                 const ChainSettings& settings,
                                                 const BackendPolicy& policy,
                                                 const BackendContext& context);

/// @brief The choice to report for an image whose device run failed.
/// @param error What the device path threw.
/// @return The CPU, with the error in the reason.
[[nodiscard]] BackendChoice device_failed(const std::exception& error);

/// @brief Remove the segments without a line, whose points spread equally in every direction.
/// @param chains What the detector found.
void remove_undirected(LineChains& chains);

/// @brief Finds line chains where the backend policy says.
class ChainSwitch {
 public:
  /// @brief Decide per image with a policy and what the machine offers.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the object.
  ChainSwitch(const BackendPolicy& policy, const BackendContext& context);

  /// @brief Free the device memory.
  ~ChainSwitch();

  /// @brief The object owns device memory, so it is not copyable.
  ChainSwitch(const ChainSwitch&) = delete;

  /// @brief The object is not assignable, for the reason it is not copyable.
  /// @return The object assigned to; the function is deleted.
  ChainSwitch& operator=(const ChainSwitch&) = delete;

  /// @brief Find the line chains of an image. A range without a line, whose points spread equally in every direction,
  /// is not among the segments.
  /// @param image The image, `CV_8UC1` with 1 to 32767 rows and columns.
  /// @param settings The settings.
  /// @return The points, the chains and the segments.
  /// @throws std::invalid_argument For another image, for what `check_chain_settings` refuses, and when the upper
  /// threshold is below the lower one.
  [[nodiscard]] LineChains detect(const cv::Mat& image, const ChainSettings& settings);

  /// @brief The choice of the last `detect` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace detail
}  // namespace lsfm
