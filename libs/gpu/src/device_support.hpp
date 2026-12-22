//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_support.hpp
/// @brief Which images and derivative kernels the device filters handle as the CPU does.

#pragma once

#include <opencv2/core.hpp>

#include <cstddef>
#include <optional>
#include <string>

namespace lsfm {
namespace detail {

/// @brief Why a separable derivative of an image has to run on the CPU, whatever the policy says.
/// @param img The image, not empty.
/// @param taps The number of taps of the derivative's kernels.
/// @return The reason, or nothing when the device filters give the CPU's result.
[[nodiscard]] std::optional<std::string> reason_to_filter_on_cpu(const cv::Mat& img, std::size_t taps);

}  // namespace detail
}  // namespace lsfm
