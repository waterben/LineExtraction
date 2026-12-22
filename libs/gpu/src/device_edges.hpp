//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_edges.hpp
/// @brief The CUDA side of the switched edge source, behind an interface that names no CUDA type.

#pragma once

#include "nms_kernel.hpp"
#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief One result of the device edges that is downloaded when it is read.
enum class EdgeResult : std::uint8_t {
  kGx,        ///< @brief The x derivative, `CV_16S`
  kGy,        ///< @brief The y derivative, `CV_16S`
  kMagnitude  ///< @brief The squared magnitude, `CV_32S`
};

/// @brief An edge source that runs on a CUDA device with given separable kernels.
class DeviceEdges {
 public:
  /// @brief Destroy the device state.
  virtual ~DeviceEdges() = default;

  /// @brief Upload an image, compute its edges on the device and download the direction map and the seeds.
  /// @param img A single-channel 8-bit host image.
  /// @param suppression The thresholds, the border and the directions.
  /// @param[out] direction_map The `CV_8S` direction map, -1 where no edge is kept.
  /// @param[out] seeds The linear indices of the seeds in row-major order.
  virtual void process(const cv::Mat& img,
                       const Suppression& suppression,
                       cv::Mat& direction_map,
                       std::vector<std::size_t>& seeds) = 0;

  /// @brief Download one more result of the last `process`.
  /// @param which The result.
  /// @param[out] out The host image.
  virtual void fetch(EdgeResult which, cv::Mat& out) const = 0;
};

/// @brief Create the device edges.
/// @param derivative The derivative kernel, 1-D, integral values.
/// @param smoothing The smoothing kernel, 1-D, integral values.
/// @param device The CUDA device index.
/// @return The edges, or null in a build without CUDA.
[[nodiscard]] std::unique_ptr<DeviceEdges> make_device_edges(const cv::Mat& derivative,
                                                             const cv::Mat& smoothing,
                                                             int device);

}  // namespace detail
}  // namespace lsfm
