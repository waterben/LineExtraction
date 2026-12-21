//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_frequency.hpp"

#if defined(LSFM_WITH_CUDA)
#  include <opencv2/core/cuda.hpp>
#  include <opencv2/cudaarithm.hpp>

#  include <array>
#  include <utility>
#  include <vector>
#endif

namespace lsfm {
namespace detail {

#if defined(LSFM_WITH_CUDA)

namespace {

constexpr double kPi = 3.14159265358979323846;

/// @brief The filters of one scale on the device.
struct DeviceScale {
  cv::cuda::GpuMat even{};  ///< @brief The even filter in both channels, so a per-element product scales the spectrum
  cv::cuda::GpuMat odd{};   ///< @brief The odd filter as complex numbers
};

class CudaDeviceFrequency final : public DeviceFrequency {
 public:
  explicit CudaDeviceFrequency(int device) : device_(device) { cv::cuda::setDevice(device_); }

  void set_bank(const FrequencyBank& bank) override {
    cv::cuda::setDevice(device_);
    image_ = bank.image;
    dft_ = bank.dft;
    swap_odd_ = bank.swap_odd;

    // Complex to complex both ways: the odd filter is not Hermitian, so its response is complex.
    forward_ = cv::cuda::createDFT(dft_, cv::DFT_COMPLEX_INPUT);
    inverse_ = cv::cuda::createDFT(dft_, cv::DFT_COMPLEX_INPUT | cv::DFT_INVERSE | cv::DFT_SCALE);

    scales_.clear();
    for (const FrequencyScale& scale : bank.scales) {
      cv::Mat even;
      cv::merge(std::vector<cv::Mat>{scale.even, scale.even}, even);
      DeviceScale uploaded;
      uploaded.even.upload(even);
      uploaded.odd.upload(scale.odd);
      scales_.push_back(std::move(uploaded));
    }

    // cuFFT takes no gaps between rows, and OpenCV would copy such an input on every call.
    cv::cuda::createContinuous(dft_, CV_32FC2, input_);
    cv::cuda::createContinuous(dft_, CV_32FC2, product_);
    zero_.create(dft_, CV_32F);
    zero_.setTo(cv::Scalar(0));

    // The derived results are computed when first read. Their memory is taken here, where running out of it still
    // falls back to the CPU.
    for (cv::cuda::GpuMat* plane : {&odd_, &direction_, &energy_, &phase_}) plane->create(image_, CV_32FC1);
    mask_.create(image_, CV_8UC1);
  }

  void process(const cv::Mat& img) override {
    CV_Assert(img.size() == image_ && !scales_.empty());
    cv::cuda::setDevice(device_);
    have_odd_ = have_direction_ = have_energy_ = have_phase_ = false;

    // The upload of a region of a larger image copies the region only, which is what the CPU filter sees.
    source_.upload(img);
    source_.convertTo(real_, CV_32F);
    const bool pad = image_ != dft_;
    if (pad) {
      cv::cuda::copyMakeBorder(real_, padded_, 0, dft_.height - image_.height, 0, dft_.width - image_.width,
                               cv::BORDER_REPLICATE);
    }
    const std::array<cv::cuda::GpuMat, 2> planes{pad ? padded_ : real_, zero_};
    cv::cuda::merge(planes.data(), planes.size(), input_);
    forward_->compute(input_, spectrum_);

    // The quadrature bank has one scale.
    respond(scales_.front());
  }

  void fetch(FrequencyResult which, cv::Mat& out) override {
    cv::cuda::setDevice(device_);
    switch (which) {
      case FrequencyResult::kEven:
        even_.download(out);
        break;
      case FrequencyResult::kOddX:
        ox_.download(out);
        break;
      case FrequencyResult::kOddY:
        oy_.download(out);
        break;
      case FrequencyResult::kOdd:
        odd_magnitude().download(out);
        break;
      case FrequencyResult::kDirection:
        if (!have_direction_) {
          angle(ox_, oy_, direction_);
          have_direction_ = true;
        }
        direction_.download(out);
        break;
      case FrequencyResult::kEnergy:
        if (!have_energy_) {
          cv::cuda::magnitude(odd_magnitude(), even_, energy_);
          have_energy_ = true;
        }
        energy_.download(out);
        break;
      case FrequencyResult::kPhase:
        if (!have_phase_) {
          // The CPU passes the odd magnitude as x and the even response as y.
          angle(odd_magnitude(), even_, phase_);
          have_phase_ = true;
        }
        phase_.download(out);
        break;
    }
  }

 private:
  /// @brief The even and the odd response of one scale, cropped from the transform's size to the image's.
  void respond(const DeviceScale& scale) {
    const cv::Rect region(cv::Point(0, 0), image_);

    cv::cuda::multiply(spectrum_, scale.even, product_);
    inverse_->compute(product_, response_);
    cv::cuda::split(response_, even_planes_.data());
    even_ = even_planes_[0](region);

    cv::cuda::mulSpectrums(spectrum_, scale.odd, product_, 0);
    inverse_->compute(product_, response_);
    cv::cuda::split(response_, odd_planes_.data());
    ox_ = odd_planes_[swap_odd_ ? 1 : 0](region);
    oy_ = odd_planes_[swap_odd_ ? 0 : 1](region);
  }

  const cv::cuda::GpuMat& odd_magnitude() {
    if (!have_odd_) {
      cv::cuda::magnitude(ox_, oy_, odd_);
      have_odd_ = true;
    }
    return odd_;
  }

  /// @brief `atan2(y, x)` in radians from -pi to pi, as the CPU's `Polar::phase`.
  void angle(const cv::cuda::GpuMat& x, const cv::cuda::GpuMat& y, cv::cuda::GpuMat& out) {
    // phase gives 0 to 2 pi; fold what is above pi to the range of atan2.
    cv::cuda::phase(x, y, out, false);
    cv::cuda::compare(out, cv::Scalar(kPi), mask_, cv::CMP_GT);
    cv::cuda::subtract(out, cv::Scalar(2.0 * kPi), out, mask_);
  }

  int device_;
  cv::Size image_{};
  cv::Size dft_{};
  bool swap_odd_ = false;
  cv::Ptr<cv::cuda::DFT> forward_{};
  cv::Ptr<cv::cuda::DFT> inverse_{};
  std::vector<DeviceScale> scales_{};

  cv::cuda::GpuMat source_{};
  cv::cuda::GpuMat real_{};
  cv::cuda::GpuMat padded_{};
  cv::cuda::GpuMat zero_{};
  cv::cuda::GpuMat input_{};
  cv::cuda::GpuMat spectrum_{};
  cv::cuda::GpuMat product_{};
  cv::cuda::GpuMat response_{};
  // GpuMat's default constructor is explicit, so `{}` cannot value-initialize an array of them.
  std::array<cv::cuda::GpuMat, 2> even_planes_{cv::cuda::GpuMat(), cv::cuda::GpuMat()};
  std::array<cv::cuda::GpuMat, 2> odd_planes_{cv::cuda::GpuMat(), cv::cuda::GpuMat()};
  cv::cuda::GpuMat even_{};  ///< @brief The image's part of a plane of `even_planes_`
  cv::cuda::GpuMat ox_{};    ///< @brief The image's part of a plane of `odd_planes_`
  cv::cuda::GpuMat oy_{};    ///< @brief The image's part of the other plane of `odd_planes_`
  cv::cuda::GpuMat odd_{};
  cv::cuda::GpuMat direction_{};
  cv::cuda::GpuMat energy_{};
  cv::cuda::GpuMat phase_{};
  cv::cuda::GpuMat mask_{};
  bool have_odd_ = false;
  bool have_direction_ = false;
  bool have_energy_ = false;
  bool have_phase_ = false;
};

}  // namespace

std::unique_ptr<DeviceFrequency> make_device_frequency(int device) {
  return std::make_unique<CudaDeviceFrequency>(device);
}

#else

std::unique_ptr<DeviceFrequency> make_device_frequency(int) { return nullptr; }

#endif

}  // namespace detail
}  // namespace lsfm
