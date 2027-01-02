//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lbd_descriptors.hpp
/// @brief The host's part of the LBD descriptors whose band sums a device computed.

#pragma once

#include <lfd/detail/lbd_bands.hpp>
#include <opencv2/core.hpp>

namespace lsfm {
namespace detail {

/// @brief Make the descriptors of lines from the sums of their bands, on OpenCV's threads.
/// @param bands The bands of the regions.
/// @param sums `CV_32FC1` with one row of `bands.size()` sums per line, or any matrix without a row.
/// @return A matrix of its own, with one descriptor of `bands.size()` values per row of `sums`.
[[nodiscard]] cv::Mat lbd_descriptors(const LbdBands<float>& bands, const cv::Mat& sums);

}  // namespace detail
}  // namespace lsfm
