//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_derivatives.hpp
/// @brief The separable derivatives of an image on a CUDA device, which every stage that starts from a gradient shares.
///
/// Empty in a build without CUDA, since it names OpenCV's CUDA types, whose headers only a CUDA build has.

#pragma once

#if defined(LSFM_WITH_CUDA)

#  include <opencv2/core.hpp>
#  include <opencv2/core/cuda.hpp>
#  include <opencv2/cudafilters.hpp>

namespace lsfm {
namespace detail {

/// @brief The two `short` derivatives of 8-bit images, computed on a CUDA device and equal to the CPU's.
class DeviceDerivatives {
 public:
  /// @brief Create the filters on a device.
  /// @param derivative The derivative kernel, 1-D.
  /// @param smoothing The smoothing kernel, 1-D; `reason_to_derive_on_cpu` accepts the two.
  /// @param device The CUDA device index.
  DeviceDerivatives(const cv::Mat& derivative, const cv::Mat& smoothing, int device);

  /// @brief Make the device current, upload an image and filter it.
  /// @param img A single-channel 8-bit host image.
  void process(const cv::Mat& img);

  /// @brief Make the device current and filter an image that is there already.
  /// @param img A single-channel 8-bit image on the device.
  void process(const cv::cuda::GpuMat& img);

  /// @brief The same on a stream of the caller's, which then holds the derivatives' work.
  /// @param img A single-channel 8-bit image on the device, which is read on the stream.
  /// @param stream A stream that is not `Stream::Null()`.
  void process(const cv::cuda::GpuMat& img, cv::cuda::Stream& stream);

  /// @brief Make the device current, upload an image on a stream of the caller's and filter it there.
  /// @param img A single-channel 8-bit host image, which has to stay unchanged until the stream reached the upload.
  /// @param stream A stream that is not `Stream::Null()`.
  void process(const cv::Mat& img, cv::cuda::Stream& stream);

  /// @brief The last image that was uploaded here.
  /// @return A `CV_8U` device image.
  [[nodiscard]] const cv::cuda::GpuMat& image() const { return src_; }

  /// @brief The x derivative of the last image.
  /// @return A `CV_16S` device image.
  [[nodiscard]] const cv::cuda::GpuMat& gx() const { return gx16_; }

  /// @brief The y derivative of the last image.
  /// @return A `CV_16S` device image.
  [[nodiscard]] const cv::cuda::GpuMat& gy() const { return gy16_; }

 private:
  void filter(const cv::cuda::GpuMat& img, cv::cuda::Stream& stream);

  int device_;
  // Without a stream OpenCV waits for everything the device does after each filter, uploads for other work included.
  // This one takes turns with the default stream, so a kernel started there afterwards finds the derivatives finished.
  cv::cuda::Stream stream_ = cv::cuda::Stream::Null();
  cv::Ptr<cv::cuda::Filter> filter_x_{};
  cv::Ptr<cv::cuda::Filter> filter_y_{};
  cv::cuda::GpuMat src_{};
  cv::cuda::GpuMat gx32_{};
  cv::cuda::GpuMat gy32_{};
  cv::cuda::GpuMat gx16_{};
  cv::cuda::GpuMat gy16_{};
};

}  // namespace detail
}  // namespace lsfm

#endif
