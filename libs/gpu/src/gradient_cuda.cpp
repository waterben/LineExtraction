//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_gradient.hpp"

#if defined(LSFM_WITH_CUDA)
#  include <opencv2/core/cuda.hpp>
#  include <opencv2/cudaarithm.hpp>
#  include <opencv2/cudafilters.hpp>
#endif

namespace lsfm {
namespace detail {

#if defined(LSFM_WITH_CUDA)

namespace {

constexpr double kPi = 3.14159265358979323846;

/// @brief A 1-D kernel as the row of `CV_32F` the CUDA filters take.
cv::Mat as_float_row(const cv::Mat& kernel) {
  cv::Mat row;
  kernel.reshape(1, 1).convertTo(row, CV_32F);
  return row;
}

class CudaDeviceGradient final : public DeviceGradient {
 public:
  CudaDeviceGradient(const cv::Mat& derivative, const cv::Mat& smoothing, int device) : device_(device) {
    cv::cuda::setDevice(device_);
    const cv::Mat d = as_float_row(derivative);
    const cv::Mat s = as_float_row(smoothing);
    // gx: derivative along the rows, smoothing along the columns, as `cv::sepFilter2D(img, gx, ..., kx, ky)` does.
    filter_x_ = cv::cuda::createSeparableLinearFilter(CV_8UC1, CV_32FC1, d, s, cv::Point(-1, -1),
                                                      cv::BORDER_REFLECT_101, cv::BORDER_REFLECT_101);
    filter_y_ = cv::cuda::createSeparableLinearFilter(CV_8UC1, CV_32FC1, s, d, cv::Point(-1, -1),
                                                      cv::BORDER_REFLECT_101, cv::BORDER_REFLECT_101);
  }

  void process(const cv::Mat& img) override {
    cv::cuda::setDevice(device_);
    src_.upload(img);
    filter_x_->apply(src_, gx32_);
    filter_y_->apply(src_, gy32_);
    gx32_.convertTo(gx16_, CV_16S);
    gy32_.convertTo(gy16_, CV_16S);
    // The CPU computes magnitude and direction from the saturated `short` derivatives, so the device does too.
    gx16_.convertTo(gx_sat_, CV_32F);
    gy16_.convertTo(gy_sat_, CV_32F);
    cv::cuda::magnitude(gx_sat_, gy_sat_, mag_);
    // phase gives 0 to 2 pi; fold what is above pi to the range of atan2, from -pi to pi.
    cv::cuda::phase(gx_sat_, gy_sat_, dir_, false);
    cv::cuda::compare(dir_, cv::Scalar(kPi), mask_, cv::CMP_GT);
    cv::cuda::subtract(dir_, cv::Scalar(2.0 * kPi), dir_, mask_);
  }

  void fetch(DeviceResult which, cv::Mat& out) const override {
    switch (which) {
      case DeviceResult::kGx:
        gx16_.download(out);
        break;
      case DeviceResult::kGy:
        gy16_.download(out);
        break;
      case DeviceResult::kMagnitude:
        mag_.download(out);
        break;
      case DeviceResult::kDirection:
        dir_.download(out);
        break;
    }
  }

 private:
  int device_;
  cv::Ptr<cv::cuda::Filter> filter_x_{};
  cv::Ptr<cv::cuda::Filter> filter_y_{};
  cv::cuda::GpuMat src_{};
  cv::cuda::GpuMat gx32_{};
  cv::cuda::GpuMat gy32_{};
  cv::cuda::GpuMat gx16_{};
  cv::cuda::GpuMat gy16_{};
  cv::cuda::GpuMat gx_sat_{};
  cv::cuda::GpuMat gy_sat_{};
  cv::cuda::GpuMat mag_{};
  cv::cuda::GpuMat dir_{};
  cv::cuda::GpuMat mask_{};
};

}  // namespace

std::unique_ptr<DeviceGradient> make_device_gradient(const cv::Mat& derivative, const cv::Mat& smoothing, int device) {
  return std::make_unique<CudaDeviceGradient>(derivative, smoothing, device);
}

#else

std::unique_ptr<DeviceGradient> make_device_gradient(const cv::Mat&, const cv::Mat&, int) { return nullptr; }

#endif

}  // namespace detail
}  // namespace lsfm
