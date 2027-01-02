//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_gradient.hpp
/// @brief The CUDA side of the switched gradient, behind an interface that names no CUDA type.

#pragma once

#include <gpu/device_view.hpp>
#include <opencv2/core.hpp>

#include <cstdint>
#include <memory>

namespace lsfm {
namespace detail {

/// @brief One result of the device gradient that can be downloaded.
enum class DeviceResult : std::uint8_t {
  kGx,         ///< @brief The x derivative, `CV_16S`
  kGy,         ///< @brief The y derivative, `CV_16S`
  kMagnitude,  ///< @brief The L2 magnitude, `CV_32F`
  kDirection   ///< @brief The direction in radians from -pi to pi, `CV_32F`
};

/// @brief A gradient that runs on a CUDA device with given separable kernels.
class DeviceGradient {
 public:
  /// @brief Destroy the device state.
  virtual ~DeviceGradient() = default;

  /// @brief Upload an image and compute every result on the device.
  /// @param img A single-channel 8-bit host image.
  /// @param stream The stream the work runs on, which `fetch` takes too.
  virtual void process(const cv::Mat& img, DeviceStream stream) = 0;

  /// @brief Compute every result of an image that is on the device.
  /// @param img A view `check_device_image` accepts.
  /// @param stream The stream the work runs on, which `fetch` takes too.
  virtual void process(const DeviceImageView& img, DeviceStream stream) = 0;

  /// @brief Download one result of the last `process`, on its stream.
  /// @param which The result.
  /// @param[out] out The host image.
  virtual void fetch(DeviceResult which, cv::Mat& out) const = 0;
};

/// @brief Create a device gradient.
/// @param derivative The derivative kernel, 1-D, integral values.
/// @param smoothing The smoothing kernel, 1-D, integral values.
/// @param device The CUDA device index.
/// @return The gradient, or null in a build without CUDA.
[[nodiscard]] std::unique_ptr<DeviceGradient> make_device_gradient(const cv::Mat& derivative,
                                                                   const cv::Mat& smoothing,
                                                                   int device);

}  // namespace detail
}  // namespace lsfm
