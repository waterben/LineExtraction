//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#if defined(LSFM_WITH_CUDA)

#  include "device_derivatives.hpp"

namespace lsfm {
namespace detail {

namespace {

/// @brief A 1-D kernel as the row of `CV_32F` the CUDA filters take.
cv::Mat as_float_row(const cv::Mat& kernel) {
  cv::Mat row;
  kernel.reshape(1, 1).convertTo(row, CV_32F);
  return row;
}

}  // namespace

DeviceDerivatives::DeviceDerivatives(const cv::Mat& derivative, const cv::Mat& smoothing, int device)
    : device_(device) {
  cv::cuda::setDevice(device_);
  stream_ = cv::cuda::Stream();  // belongs to the device that is current now
  const cv::Mat d = as_float_row(derivative);
  const cv::Mat s = as_float_row(smoothing);
  // gx: derivative along the rows, smoothing along the columns, as `cv::sepFilter2D(img, gx, ..., kx, ky)` does.
  filter_x_ = cv::cuda::createSeparableLinearFilter(CV_8UC1, CV_32FC1, d, s, cv::Point(-1, -1), cv::BORDER_REFLECT_101,
                                                    cv::BORDER_REFLECT_101);
  filter_y_ = cv::cuda::createSeparableLinearFilter(CV_8UC1, CV_32FC1, s, d, cv::Point(-1, -1), cv::BORDER_REFLECT_101,
                                                    cv::BORDER_REFLECT_101);
}

void DeviceDerivatives::process(const cv::Mat& img) {
  cv::cuda::setDevice(device_);
  src_.upload(img);
  filter(src_, stream_);
}

void DeviceDerivatives::process(const cv::cuda::GpuMat& img) {
  cv::cuda::setDevice(device_);
  filter(img, stream_);
}

void DeviceDerivatives::process(const cv::cuda::GpuMat& img, cv::cuda::Stream& stream) {
  cv::cuda::setDevice(device_);
  filter(img, stream);
}

void DeviceDerivatives::process(const cv::Mat& img, cv::cuda::Stream& stream) {
  cv::cuda::setDevice(device_);
  src_.upload(img, stream);
  filter(src_, stream);
}

void DeviceDerivatives::filter(const cv::cuda::GpuMat& img, cv::cuda::Stream& stream) {
  filter_x_->apply(img, gx32_, stream);
  filter_y_->apply(img, gy32_, stream);
  gx32_.convertTo(gx16_, CV_16S, stream);
  gy32_.convertTo(gy16_, CV_16S, stream);
}

}  // namespace detail
}  // namespace lsfm

#endif
