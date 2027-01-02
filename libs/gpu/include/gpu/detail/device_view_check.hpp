//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_view_check.hpp
/// @brief What every stage that takes a `DeviceImageView` does with it first.

#pragma once

#include <gpu/device_view.hpp>
#include <opencv2/core.hpp>

#include <string>

namespace lsfm {
namespace detail {

/// @brief Refuse a view that is no gray 8-bit image in the memory of a device.
/// @param image The view.
/// @param device The device the stage works on.
/// @param who The stage that asks, which starts the message.
/// @throws std::invalid_argument When the view is empty, not `CV_8UC1`, has a step shorter than a row, or its memory
/// is not on that device; in a build without CUDA every view is refused.
void check_device_image(const DeviceImageView& image, int device, const std::string& who);

/// @brief Copy a checked device image to host memory, on a stream, and wait for it.
/// @param image A view `check_device_image` accepts.
/// @param stream The stream the copy runs on.
/// @return The image.
/// @throws cv::Exception When the copy fails.
[[nodiscard]] cv::Mat download_device_image(const DeviceImageView& image, DeviceStream stream);

}  // namespace detail
}  // namespace lsfm
