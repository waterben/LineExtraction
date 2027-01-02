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
#include <gpu/device_lines.hpp>
#include <gpu/device_view.hpp>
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

/// @brief Refuse a device image the line chains cannot be found in.
/// @param image The view.
/// @param device The device the detector works on.
/// @throws std::invalid_argument For what `check_device_image` refuses, and an image longer than 32767 pixels on a
/// side.
void check_detector_image(const DeviceImageView& image, int device);

/// @brief Choose the backend of an image that is on the device, before the device is tried.
/// @param image The view.
/// @param settings The settings.
/// @param policy What the caller asks for.
/// @param context What the machine offers.
/// @return The backend and the reason for it; mode auto takes the device whatever the size.
[[nodiscard]] BackendChoice choose_chain_backend(const DeviceImageView& image,
                                                 const ChainSettings& settings,
                                                 const BackendPolicy& policy,
                                                 const BackendContext& context);

/// @brief The choice to report for an image whose device run failed.
/// @param error What the device path threw.
/// @return The CPU, with the error in the reason.
[[nodiscard]] BackendChoice device_failed(const std::exception& error);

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

  /// @brief Find the line chains of an image. A range whose points spread equally in every direction is among the
  /// segments, with a horizontal line.
  /// @param image The image, `CV_8UC1` with 1 to 32767 rows and columns.
  /// @param settings The settings.
  /// @param stream The stream the work on the device runs on.
  /// @return The points, the chains and the segments.
  /// @throws std::invalid_argument For another image, for what `check_chain_settings` refuses, and when the upper
  /// threshold is below the lower one.
  [[nodiscard]] LineChains detect(const cv::Mat& image, const ChainSettings& settings, DeviceStream stream = {});

  /// @brief The same for an image that is on the policy's device. Where the policy takes the CPU, or the device fails,
  /// the image is copied to the host first.
  /// @param image The view.
  /// @param settings The settings.
  /// @param stream The stream the image is read on.
  /// @return The points, the chains and the segments.
  /// @throws std::invalid_argument As in the other overload, and for a view that is not on the policy's device.
  /// @throws cv::Exception When the image cannot be copied to the host for the CPU.
  [[nodiscard]] LineChains detect(const DeviceImageView& image,
                                  const ChainSettings& settings,
                                  DeviceStream stream = {});

  /// @brief Find what `detect` finds and leave it on the device. Only the device can do that, so there is no fallback
  /// to the CPU, and mode auto takes the device whatever the size.
  /// @param image The image, as in `detect`.
  /// @param settings The settings.
  /// @param stream The stream the work runs on.
  /// @return The handle to the result.
  /// @throws std::invalid_argument As `detect` does.
  /// @throws std::runtime_error When the policy takes the CPU, with the reason, or a CUDA call fails.
  [[nodiscard]] DeviceLines detect_to_device(const cv::Mat& image,
                                             const ChainSettings& settings,
                                             DeviceStream stream = {});

  /// @brief The same for an image that is on the policy's device.
  /// @param image The view.
  /// @param settings The settings.
  /// @param stream The stream the work runs on.
  /// @return The handle to the result.
  /// @throws std::invalid_argument As `detect` does.
  /// @throws std::runtime_error As in the other overload.
  [[nodiscard]] DeviceLines detect_to_device(const DeviceImageView& image,
                                             const ChainSettings& settings,
                                             DeviceStream stream = {});

  /// @brief The choice of the last `detect` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const;

  /// @brief The gradient of the last `detect`. Where that ran on the device, the first call copies it to the host.
  /// @return The derivatives; empty ones where there is no detection, and for an image of fewer than three rows or
  /// columns.
  /// @throws cv::Exception When the copy from the device fails.
  [[nodiscard]] const ChainGradient& gradient() const;

  /// @brief Forget the gradient of the last detection.
  void forget();

 private:
  // The part of `detect_to_device` both kinds of image share, after the image was checked.
  template <class Image>
  DeviceLines run_on_device(const Image& image, cv::Size size, const ChainSettings& settings, DeviceStream stream);

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace detail
}  // namespace lsfm
