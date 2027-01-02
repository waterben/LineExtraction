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
#  include <optional>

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

/// @brief The last work an object queued on a stream of the caller's, which may still run when the next call comes.
///
/// Work on one stream runs in order, so the next call on the same stream may write the object's buffers again. A call
/// on another stream is not ordered behind it and would write them while they are read.
class StreamHandover {
 public:
  /// @brief Call before the object's buffers are written for work on a stream: waits for what is queued on another one.
  /// @param next The stream of the new work.
  void before(DeviceStream next) {
    if (pending_ == nullptr || next.handle() == pending_) return;
    done_->waitForCompletion();
    pending_ = nullptr;
  }

  /// @brief Call after the work was queued.
  /// @param stream The stream it was queued on; OpenCV has waited for the default one.
  /// @param on The same stream, as OpenCV takes it.
  void after(DeviceStream stream, cv::cuda::Stream& on) {
    pending_ = stream.handle();
    if (pending_ == nullptr) return;
    // An event stays valid when the caller destroys the stream it was recorded on.
    if (!done_) done_.emplace();
    done_->record(on);
  }

 private:
  void* pending_ = nullptr;
  std::optional<cv::cuda::Event> done_{};
};

}  // namespace detail
}  // namespace lsfm

#endif
