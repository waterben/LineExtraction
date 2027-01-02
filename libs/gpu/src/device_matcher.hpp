//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_matcher.hpp
/// @brief The CUDA side of the switched matcher, behind an interface that names no CUDA type.

#pragma once

#include <opencv2/core.hpp>

#include <memory>

namespace lsfm {
namespace detail {

/// @brief A brute-force search by L2 distance that runs on a CUDA device.
class DeviceMatcher {
 public:
  /// @brief Destroy the device state.
  virtual ~DeviceMatcher() = default;

  /// @brief Find the `k` nearest candidates of every query on the device.
  /// @param queries The query descriptors, one per row, `CV_32FC1`, at least one.
  /// @param candidates The candidate descriptors, `CV_32FC1` with the columns of `queries`, at least one.
  /// @param k The number of candidates per query, from 1 to the number of candidates.
  /// @return `CV_32SC1`, one row per query and `k` columns: candidate rows, -1 where the device found none.
  [[nodiscard]] virtual cv::Mat nearest(const cv::Mat& queries, const cv::Mat& candidates, int k) = 0;
};

/// @brief Create a device matcher.
/// @param device The CUDA device index.
/// @return The matcher, or null in a build without CUDA.
[[nodiscard]] std::unique_ptr<DeviceMatcher> make_device_matcher(int device);

}  // namespace detail
}  // namespace lsfm
