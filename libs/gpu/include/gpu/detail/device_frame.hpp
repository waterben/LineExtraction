//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_frame.hpp
/// @brief One frame on its way to a CUDA device: a copy in host memory the device can read, and its upload.

#pragma once

#include <opencv2/core.hpp>

#include <memory>

namespace lsfm {
namespace detail {

/// @brief The buffers of one frame, kept from frame to frame of one size.
///
/// The upload runs beside whatever else the device does: from page-locked memory, and on a device stream that does not
/// wait for the default stream, where the kernels run. One thread uses an object at a time; it may be another one for
/// every call.
class DeviceFrame {
 public:
  /// @brief Prepare a device.
  /// @param device The CUDA device index.
  /// @throws std::out_of_range When there is no such device, which is always so in a build without CUDA.
  explicit DeviceFrame(int device = 0);

  /// @brief Wait for the last upload and free the buffers.
  ~DeviceFrame();

  /// @brief The object owns device memory, so it is not copyable.
  DeviceFrame(const DeviceFrame&) = delete;

  /// @brief The object is not assignable, for the reason it is not copyable.
  /// @return The object assigned to; the function is deleted.
  DeviceFrame& operator=(const DeviceFrame&) = delete;

  /// @brief Copy an image and start its upload.
  /// @param image A `CV_8UC1` image that is not empty; it may change once the call returns.
  /// @throws cv::Exception For another image, and when the device or the memory fails.
  void start_upload(const cv::Mat& image);

  /// @brief Wait until the image is on the device.
  /// @throws cv::Exception When the upload failed.
  void wait();

  /// @brief The copy of the image in host memory, which the next `start_upload` overwrites.
  /// @return The image; empty before the first upload. It points into the object.
  [[nodiscard]] const cv::Mat& host() const;

 private:
  friend class DeviceLineChains;

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace detail
}  // namespace lsfm
