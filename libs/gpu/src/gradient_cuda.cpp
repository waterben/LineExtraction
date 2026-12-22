//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_gradient.hpp"

#if defined(LSFM_WITH_CUDA)
#  include "device_derivatives.hpp"
#  include <opencv2/core/cuda.hpp>
#  include <opencv2/cudaarithm.hpp>
#endif

namespace lsfm {
namespace detail {

#if defined(LSFM_WITH_CUDA)

namespace {

constexpr double kPi = 3.14159265358979323846;

class CudaDeviceGradient final : public DeviceGradient {
 public:
  CudaDeviceGradient(const cv::Mat& derivative, const cv::Mat& smoothing, int device)
      : derivatives_(derivative, smoothing, device) {}

  void process(const cv::Mat& img) override {
    derivatives_.process(img);
    // The CPU computes magnitude and direction from the saturated `short` derivatives, so the device does too.
    derivatives_.gx().convertTo(gx_sat_, CV_32F);
    derivatives_.gy().convertTo(gy_sat_, CV_32F);
    cv::cuda::magnitude(gx_sat_, gy_sat_, mag_);
    // phase gives 0 to 2 pi; fold what is above pi to the range of atan2, from -pi to pi.
    cv::cuda::phase(gx_sat_, gy_sat_, dir_, false);
    cv::cuda::compare(dir_, cv::Scalar(kPi), mask_, cv::CMP_GT);
    cv::cuda::subtract(dir_, cv::Scalar(2.0 * kPi), dir_, mask_);
  }

  void fetch(DeviceResult which, cv::Mat& out) const override {
    switch (which) {
      case DeviceResult::kGx:
        derivatives_.gx().download(out);
        break;
      case DeviceResult::kGy:
        derivatives_.gy().download(out);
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
  DeviceDerivatives derivatives_;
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
