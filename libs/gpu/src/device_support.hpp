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

/// @brief Why the `short` derivatives of kernels with fractions have to come from the CPU.
///
/// Both backends sum the products in `float`, each in its own order, and round the sum to a whole number. They round
/// alike as long as no sum can lie closer to the middle of two whole numbers than its error.
/// @param derivative The derivative kernel, 1-D.
/// @param smoothing The smoothing kernel, 1-D.
/// @return The reason, or nothing when both backends round every response to an 8-bit image alike, as they do for
/// whole weights.
[[nodiscard]] std::optional<std::string> reason_to_round_on_cpu(const cv::Mat& derivative, const cv::Mat& smoothing);

}  // namespace detail
}  // namespace lsfm
