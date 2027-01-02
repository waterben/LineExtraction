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

/// @brief The same for an image on the device, which is an image of its own: only its size and the kernel decide.
/// @param size The size of the image.
/// @param taps The number of taps of the derivative's kernels.
/// @return The reason, or nothing when the device filters give the CPU's result.
[[nodiscard]] std::optional<std::string> reason_to_filter_on_cpu(const cv::Size& size, std::size_t taps);

/// @brief Why a filter whose weights are whole numbers has too large a response for the two backends to agree.
/// @param filter The name of the filter, for the reason.
/// @param response The largest absolute response to an 8-bit image.
/// @return The reason, or nothing for a response of up to 2^24, up to which a `float` holds every whole number.
[[nodiscard]] std::optional<std::string> reason_for_response(const std::string& filter, double response);

/// @brief Why the `short` derivatives of two kernels have to come from the CPU, whatever the 8-bit image.
///
/// Both backends round to whole numbers what the device, and for weights with fractions the CPU too, sums in `float`,
/// each in its own order. For whole weights the sums are exact up to 2^24. Else the two round alike as long as no sum
/// can lie closer to the middle of two whole numbers than its error.
/// @param derivative The derivative kernel, 1-D.
/// @param smoothing The smoothing kernel, 1-D.
/// @return The reason, or nothing when both backends give the same derivatives.
[[nodiscard]] std::optional<std::string> reason_to_derive_on_cpu(const cv::Mat& derivative, const cv::Mat& smoothing);

}  // namespace detail
}  // namespace lsfm
