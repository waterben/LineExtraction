//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_frame_buffers.hpp
/// @brief The buffers behind a `DeviceFrame`, for the code that reads its device image.
///
/// Empty in a build without CUDA, since it names OpenCV's CUDA types, whose headers only a CUDA build has.

#pragma once

#if defined(LSFM_WITH_CUDA)

#  include <gpu/detail/device_frame.hpp>
#  include <opencv2/core.hpp>
#  include <opencv2/core/cuda.hpp>

#  include <cstddef>

namespace lsfm {
namespace detail {

/// @brief What `cudaStreamCreateWithFlags` takes for a stream that does not wait for the default stream, nor that one
/// for it: `cudaStreamNonBlocking`, a name of a header the C++ files do not include.
constexpr std::size_t kNonBlockingStream = 1;

struct DeviceFrame::Impl {
  explicit Impl(int index) : device(index) {}

  int device;
  cv::cuda::HostMem pinned{cv::cuda::HostMem::PAGE_LOCKED};
  cv::Mat host{};  // a header of `pinned`
  cv::cuda::GpuMat image{};
  cv::cuda::Stream stream{kNonBlockingStream};
};

}  // namespace detail
}  // namespace lsfm

#endif
