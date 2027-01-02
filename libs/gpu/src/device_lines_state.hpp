//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_lines_state.hpp
/// @brief What a `DeviceLines` handle holds, and the pool its device memory goes back to.

#pragma once

#include <gpu/detail/line_chains.hpp>
#include <gpu/device_lines.hpp>

#if defined(LSFM_WITH_CUDA)
#  include <opencv2/core/cuda.hpp>
#endif

#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace lsfm {

#if defined(LSFM_WITH_CUDA)

namespace detail {

/// @brief The device memory of one result, kept from result to result.
struct DeviceLinesBuffers {
  cv::cuda::GpuMat gx{};             ///< @brief `CV_16S`, the x derivative
  cv::cuda::GpuMat gy{};             ///< @brief `CV_16S`, the y derivative
  cv::cuda::GpuMat direction_map{};  ///< @brief `CV_8S`, the edge map
  cv::cuda::GpuMat points{};         ///< @brief One row of `ChainPoint`s, as `CV_32SC1`
  cv::cuda::GpuMat chains{};         ///< @brief One row of `PointRange`s, as `CV_32SC1`
  cv::cuda::GpuMat segments{};       ///< @brief One row of `FittedRange`s, as `CV_32SC1`
};

/// @brief The buffers no handle holds. A handle gives its buffers back from any thread, also after the detector that
/// made them is gone.
class DeviceLinesPool : public std::enable_shared_from_this<DeviceLinesPool> {
 public:
  /// @brief Buffers no handle holds, new ones when all are held.
  /// @return The buffers, which come back here when the last owner releases them.
  std::shared_ptr<DeviceLinesBuffers> take() {
    std::unique_ptr<DeviceLinesBuffers> buffers;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (!free_.empty()) {
        buffers = std::move(free_.back());
        free_.pop_back();
      }
    }
    if (!buffers) buffers = std::make_unique<DeviceLinesBuffers>();
    return std::shared_ptr<DeviceLinesBuffers>(buffers.release(),
                                               [pool = shared_from_this()](DeviceLinesBuffers* released) {
                                                 const std::lock_guard<std::mutex> lock(pool->mutex_);
                                                 pool->free_.emplace_back(released);
                                               });
  }

 private:
  std::mutex mutex_{};
  std::vector<std::unique_ptr<DeviceLinesBuffers>> free_{};
};

}  // namespace detail

#endif

struct DeviceLines::State {
  cv::Size size{};
  int device = 0;
  DeviceStream stream{};
  bool has_gradient = false;
  int points = 0;
  int chains = 0;
  int segments = 0;
#if defined(LSFM_WITH_CUDA)
  std::shared_ptr<detail::DeviceLinesBuffers> buffers{};
  mutable cv::cuda::Event ready{};  // recorded behind the last copy into the buffers
#endif

  // What was copied to the host, once, on the first request.
  mutable std::once_flag copied{};
  mutable std::vector<Vec2i> host_points{};
  mutable EdgeSegmentVector host_chains{};
  mutable EdgeSegmentVector host_supports{};
  mutable std::vector<LineSegment<float>> host_segments{};
};

}  // namespace lsfm
