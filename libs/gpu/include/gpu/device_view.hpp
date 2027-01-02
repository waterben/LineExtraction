//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_view.hpp
/// @brief An image that already lies in device memory, and the CUDA stream work on it runs on.
///
/// The header names no CUDA type, and it converts from OpenCV's `GpuMat` without a CUDA build of OpenCV.

#pragma once

#include <opencv2/core.hpp>

#include <cstddef>
#include <type_traits>

namespace lsfm {

/// @brief A CUDA stream, held as the `void*` its `cudaStream_t` is.
///
/// The default object stands for the default stream, which is what the calls without a stream use. The object owns
/// nothing: the stream must outlive every call that gets it.
///
/// Work that is given a stream of its own runs on that stream alone, and so beside work on other streams. A stream that
/// is to run beside the default stream has to be made with `cudaStreamNonBlocking`, or nothing else may use the
/// default stream; a stream of OpenCV's, `cv::cuda::Stream(cudaStreamNonBlocking)`, gives its handle with `cudaPtr()`.
class DeviceStream {
 public:
  /// @brief The default stream.
  DeviceStream() = default;

  /// @brief A stream of the caller's.
  /// @param stream A `cudaStream_t` of the device the work runs on, or null for the default stream.
  explicit DeviceStream(void* stream) : stream_(stream) {}

  /// @brief The stream.
  /// @return The `cudaStream_t` as a `void*`; null for the default stream.
  [[nodiscard]] void* handle() const { return stream_; }

 private:
  void* stream_ = nullptr;
};

/// @brief A gray 8-bit image in device memory, which this view does not own.
///
/// A call that takes a view reads the memory on its stream, after what was queued there before it. Whoever wrote the
/// image on another stream or from the host has to order that write before the call, with an event or a
/// synchronization. The view is an image of its own: a region of a larger device image is read without the pixels
/// around it.
///
/// A view of an OpenCV `GpuMat` is `DeviceImageView::of(mat)`, and the other way round
/// `cv::cuda::GpuMat(view.rows, view.cols, view.type, const_cast<void*>(view.data), view.step)`.
struct DeviceImageView {
  const void* data = nullptr;  ///< @brief The first pixel, in the memory of `device`
  std::size_t step = 0;        ///< @brief The bytes from one row to the next
  int rows = 0;                ///< @brief The height in pixels
  int cols = 0;                ///< @brief The width in pixels
  int type = CV_8UC1;          ///< @brief The OpenCV type of the pixels
  int device = 0;              ///< @brief The CUDA device the memory belongs to

  /// @brief A view of a device image with the members of `cv::cuda::GpuMat`.
  /// @tparam Image A type with `data`, `step`, `rows`, `cols` and `type()`, such as `cv::cuda::GpuMat`.
  /// @param image The image, which has to stay alive and unchanged while the view is used.
  /// @param device The CUDA device the image is on.
  /// @return The view.
  template <class Image>
  [[nodiscard]] static DeviceImageView of(const Image& image, int device = 0) {
    static_assert(!std::is_base_of_v<cv::Mat, Image>, "a cv::Mat lies in host memory");
    return DeviceImageView{image.data, static_cast<std::size_t>(image.step), image.rows, image.cols, image.type(),
                           device};
  }
};

}  // namespace lsfm
