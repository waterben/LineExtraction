//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_edges.hpp
/// @brief The CUDA side of the switched edge source, behind an interface that names no CUDA type.

#pragma once

#include "crossing_kernel.hpp"
#include "laplace_kernel.hpp"
#include "linking_kernel.hpp"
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
  kGx,         ///< @brief The x derivative, `CV_16S`
  kGy,         ///< @brief The y derivative, `CV_16S`
  kMagnitude,  ///< @brief The squared magnitude, `CV_32S`
  kLaplace     ///< @brief The Laplacian, `CV_16S`, after `process_crossings` only
};

/// @brief An edge source that runs on a CUDA device with given separable kernels.
class DeviceEdges {
 public:
  /// @brief Destroy the device state.
  virtual ~DeviceEdges() = default;

  /// @brief Upload an image, suppress its gradient on the device and download the direction map and the seeds.
  /// @param img A single-channel 8-bit host image.
  /// @param suppression The thresholds, the border and the directions.
  /// @param[out] direction_map The `CV_8S` direction map, -1 where no edge is kept.
  /// @param[out] seeds The linear indices of the seeds in row-major order.
  virtual void process(const cv::Mat& img,
                       const Suppression& suppression,
                       cv::Mat& direction_map,
                       std::vector<std::size_t>& seeds) = 0;

  /// @brief Upload an image, find the zero crossings of its Laplacian on the device and download the direction map and
  /// the seeds. The derivatives and the magnitude are computed as well.
  /// @param img A single-channel 8-bit host image.
  /// @param laplace The weights of the Laplacian.
  /// @param search The thresholds, the border and how to mark a crossing.
  /// @param along_gradient True to search along the gradient, false between a pixel and its right and lower neighbor.
  /// @param[out] direction_map The `CV_8S` direction map, -1 or -2 where no edge is kept.
  /// @param[out] seeds The linear indices of the seeds in the order the CPU finds them.
  virtual void process_crossings(const cv::Mat& img,
                                 const LaplaceWeights& laplace,
                                 const CrossingSearch& search,
                                 bool along_gradient,
                                 cv::Mat& direction_map,
                                 std::vector<std::size_t>& seeds) = 0;

  /// @brief Download one more result of the last image.
  /// @param which The result.
  /// @param[out] out The host image.
  virtual void fetch(EdgeResult which, cv::Mat& out) const = 0;

  /// @brief Link the edges of the last image to their seeds on the device and download the map.
  /// @param map Which map to make.
  /// @param[out] out The host image, `CV_8S` or `CV_8U` as the map says.
  virtual void link(LinkedMap map, cv::Mat& out) = 0;

  /// @brief Count the squared magnitudes of the last image as `ThresholdOtsu` does.
  /// @param lower The magnitude at which the first bin begins.
  /// @param scale The bins per unit of magnitude, positive and finite.
  /// @param single_precision True to compute the bin in `float`, false in `double`.
  /// @param[in,out] bins The counts; the size says how many bins there are, at most `kMaxDeviceBins`.
  /// @param[out] tops The largest magnitude in each bin, 0 for an empty one.
  virtual void histogram(
      double lower, double scale, bool single_precision, std::vector<std::size_t>& bins, std::vector<int>& tops) = 0;

  /// @brief The largest squared magnitude of the last image.
  /// @param border The width of the frame that is left out.
  /// @return The maximum, at least 0.
  virtual int magnitude_max(int border) = 0;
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
