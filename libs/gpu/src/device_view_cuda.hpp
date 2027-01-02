//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_view_cuda.hpp
/// @brief A `DeviceStream` and a `DeviceImageView` as OpenCV's CUDA types.
///
/// Empty in a build without CUDA, since it names OpenCV's CUDA types, whose headers only a CUDA build has.

#pragma once

#if defined(LSFM_WITH_CUDA)

#  include "stream_handle.hpp"
#  include <gpu/device_view.hpp>
#  include <opencv2/core/cuda.hpp>

#  include <cstddef>

namespace lsfm {
namespace detail {

/// @brief The handle of a stream.
inline StreamHandle stream_handle(DeviceStream stream) { return static_cast<StreamHandle>(stream.handle()); }

/// @brief A stream as OpenCV takes it, which does not own it. The default stream is OpenCV's `Stream::Null()`, with
/// which OpenCV waits for the device after its calls, as it did before streams were taken.
inline cv::cuda::Stream opencv_stream(DeviceStream stream) {
  if (stream.handle() == nullptr) return cv::cuda::Stream::Null();
  return cv::cuda::wrapStream(reinterpret_cast<std::size_t>(stream.handle()));
}

/// @brief A `GpuMat` header on the memory of a view, without a copy.
inline cv::cuda::GpuMat as_gpu_mat(const DeviceImageView& image) {
  return cv::cuda::GpuMat(image.rows, image.cols, image.type, const_cast<void*>(image.data), image.step);
}

}  // namespace detail
}  // namespace lsfm

#endif
