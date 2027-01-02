//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_frequency.hpp"

#if defined(LSFM_WITH_CUDA)
#  include "device_view_cuda.hpp"
#  include <opencv2/core/cuda.hpp>
#  include <opencv2/cudaarithm.hpp>

#  include <array>
#  include <optional>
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
    handover_.before(DeviceStream());  // the bank is replaced below
    image_ = bank.image;
    dft_ = bank.dft;
    swap_odd_ = bank.swap_odd;
    congruency_ = bank.congruency;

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
    // The bank is read on whatever stream the next image comes with, so it has to be there.
    cv::cuda::Stream::Null().waitForCompletion();

    // The derived results are computed when first read. Their memory is taken here, where running out of it still
    // falls back to the CPU.
    for (cv::cuda::GpuMat* plane : {&odd_, &direction_, &energy_, &phase_}) plane->create(image_, CV_32FC1);
    mask_.create(image_, CV_8UC1);
    if (congruency_) {
      for (cv::cuda::GpuMat* plane : {&sum_even_, &sum_ox_, &sum_oy_, &sum_amplitude_, &max_amplitude_, &amplitude_,
                                      &scratch_a_, &scratch_b_, &scratch_c_}) {
        plane->create(image_, CV_32FC1);
      }
    }
  }

  void process(const cv::Mat& img, DeviceStream stream) override {
    CV_Assert(img.size() == image_ && !scales_.empty());
    cv::cuda::setDevice(device_);
    handover_.before(stream);
    stream_ = opencv_stream(stream);
    // The upload of a region of a larger image copies the region only, which is what the CPU filter sees.
    if (stream.handle() == nullptr) {
      source_.upload(img);
    } else {
      source_.upload(img, stream_);
    }
    filter(source_);
    handover_.after(stream, stream_);
  }

  void process(const DeviceImageView& img, DeviceStream stream) override {
    CV_Assert(cv::Size(img.cols, img.rows) == image_ && !scales_.empty());
    cv::cuda::setDevice(device_);
    handover_.before(stream);
    stream_ = opencv_stream(stream);
    // Read only: the header points into the caller's memory.
    filter(as_gpu_mat(img));
    handover_.after(stream, stream_);
  }

 private:
  /// @brief Transform an image on the device and compute what every result comes from.
  void filter(const cv::cuda::GpuMat& image) {
    have_odd_ = have_direction_ = have_energy_ = have_phase_ = have_congruency_ = false;
    image.convertTo(real_, CV_32F, stream_);
    const bool pad = image_ != dft_;
    if (pad) {
      cv::cuda::copyMakeBorder(real_, padded_, 0, dft_.height - image_.height, 0, dft_.width - image_.width,
                               cv::BORDER_REPLICATE, cv::Scalar(), stream_);
    }
    const std::array<cv::cuda::GpuMat, 2> planes{pad ? padded_ : real_, zero_};
    cv::cuda::merge(planes.data(), planes.size(), input_, stream_);
    forward_->compute(input_, spectrum_, stream_);

    if (congruency_) {
      accumulate();
    } else {
      // A quadrature bank has one scale.
      respond(scales_.front());
    }
  }


 public:
  void fetch(FrequencyResult which, cv::Mat& out) override {
    cv::cuda::setDevice(device_);
    switch (which) {
      case FrequencyResult::kEven:
        download(even_, out);
        break;
      case FrequencyResult::kOddX:
        download(ox_, out);
        break;
      case FrequencyResult::kOddY:
        download(oy_, out);
        break;
      case FrequencyResult::kOdd:
        download(odd_magnitude(), out);
        break;
      case FrequencyResult::kDirection:
        if (!have_direction_) {
          angle(ox_, oy_, direction_);
          have_direction_ = true;
        }
        download(direction_, out);
        break;
      case FrequencyResult::kEnergy:
        download(energy(), out);
        break;
      case FrequencyResult::kPhase:
        if (!have_phase_) {
          // The CPU passes the odd magnitude as x and the even response as y.
          angle(odd_magnitude(), even_, phase_);
          have_phase_ = true;
        }
        download(phase_, out);
        break;
      case FrequencyResult::kPhaseCongruency:
        CV_Assert(congruency_.has_value());
        if (!have_congruency_) {
          phase_congruency();
          have_congruency_ = true;
        }
        // phase_congruency leaves its result here, where it stays until the next image.
        download(scratch_c_, out);
        break;
    }
  }

 private:
  void download(const cv::cuda::GpuMat& from, cv::Mat& to) {
    from.download(to, stream_);
    stream_.waitForCompletion();
  }

  /// @brief The even and the odd response of one scale, cropped from the transform's size to the image's.
  void respond(const DeviceScale& scale) {
    const cv::Rect region(cv::Point(0, 0), image_);

    cv::cuda::multiply(spectrum_, scale.even, product_, 1, -1, stream_);
    inverse_->compute(product_, response_, stream_);
    cv::cuda::split(response_, even_planes_.data(), stream_);
    even_ = even_planes_[0](region);

    cv::cuda::mulSpectrums(spectrum_, scale.odd, product_, 0, false, stream_);
    inverse_->compute(product_, response_, stream_);
    cv::cuda::split(response_, odd_planes_.data(), stream_);
    ox_ = odd_planes_[swap_odd_ ? 1 : 0](region);
    oy_ = odd_planes_[swap_odd_ ? 0 : 1](region);
  }

  /// @brief Sum the responses and the amplitude over the scales, keep the largest amplitude of a scale and estimate
  /// the noise from the first one.
  void accumulate() {
    const int scales = static_cast<int>(scales_.size());
    for (std::size_t s = 0; s != scales_.size(); ++s) {
      respond(scales_[s]);
      cv::cuda::magnitude(ox_, oy_, amplitude_, stream_);
      cv::cuda::magnitude(amplitude_, even_, amplitude_, stream_);
      if (s == 0) {
        // The first scale overwrites what the image before left.
        even_.copyTo(sum_even_, stream_);
        ox_.copyTo(sum_ox_, stream_);
        oy_.copyTo(sum_oy_, stream_);
        amplitude_.copyTo(sum_amplitude_, stream_);
        amplitude_.copyTo(max_amplitude_, stream_);
        // The estimate runs on the host with the CPU operators' own functions, on one downloaded plane.
        if (needs_first_amplitude(*congruency_)) download(amplitude_, host_amplitude_);
        threshold_ = noise_threshold(host_amplitude_, scales, *congruency_);
      } else {
        cv::cuda::add(sum_even_, even_, sum_even_, cv::noArray(), -1, stream_);
        cv::cuda::add(sum_ox_, ox_, sum_ox_, cv::noArray(), -1, stream_);
        cv::cuda::add(sum_oy_, oy_, sum_oy_, cv::noArray(), -1, stream_);
        cv::cuda::add(sum_amplitude_, amplitude_, sum_amplitude_, cv::noArray(), -1, stream_);
        cv::cuda::max(max_amplitude_, amplitude_, max_amplitude_, stream_);
      }
    }
    // Every result is read from the sums.
    even_ = sum_even_;
    ox_ = sum_ox_;
    oy_ = sum_oy_;
  }

  /// @brief The phase congruency of the sums, `weight * max(1 - gain * acos(t), 0) * max(energy - T, 0) / (energy +
  /// eps)` with `t = energy / (sum of amplitudes + eps)`, left in `scratch_c_`.
  void phase_congruency() {
    const PhaseCongruencyParameters& p = *congruency_;
    const cv::cuda::GpuMat& local = energy();
    const cv::Scalar eps(kPhaseCongruencyEpsilon);
    const cv::Scalar zero(0.0);
    const cv::Scalar one(1.0);
    cv::cuda::GpuMat& a = scratch_a_;
    cv::cuda::GpuMat& b = scratch_b_;
    cv::cuda::GpuMat& c = scratch_c_;

    // t, which rounding can put above 1, where it has no arc cosine.
    cv::cuda::add(sum_amplitude_, eps, a, cv::noArray(), -1, stream_);
    cv::cuda::divide(local, a, a, 1, -1, stream_);
    cv::cuda::min(a, one, a, stream_);
    // cudaarithm has no acos: acos(t) is the angle of (t, sqrt(1 - t^2)). (1 - t)(1 + t) keeps the precision of
    // 1 - t near 1, which 1 - t * t loses.
    cv::cuda::subtract(one, a, b, cv::noArray(), -1, stream_);
    cv::cuda::add(a, one, c, cv::noArray(), -1, stream_);
    cv::cuda::multiply(b, c, b, 1, -1, stream_);
    cv::cuda::sqrt(b, b, stream_);
    cv::cuda::phase(a, b, b, false, stream_);
    // The phase deviation factor, max(1 - gain * acos(t), 0).
    cv::cuda::multiply(b, cv::Scalar(-p.deviation_gain), b, 1, -1, stream_);
    cv::cuda::add(b, one, b, cv::noArray(), -1, stream_);
    cv::cuda::max(b, zero, b, stream_);
    // Times max(energy - T, 0) / (energy + eps).
    cv::cuda::subtract(local, cv::Scalar(threshold_), a, cv::noArray(), -1, stream_);
    cv::cuda::max(a, zero, a, stream_);
    cv::cuda::multiply(b, a, b, 1, -1, stream_);
    cv::cuda::add(local, eps, a, cv::noArray(), -1, stream_);
    cv::cuda::divide(b, a, b, 1, -1, stream_);
    // The frequency spread weight, 1 / (1 + exp((cut_off - width) * gain)).
    cv::cuda::add(max_amplitude_, eps, a, cv::noArray(), -1, stream_);
    cv::cuda::divide(sum_amplitude_, a, a, 1, -1, stream_);
    cv::cuda::subtract(a, one, a, cv::noArray(), -1, stream_);
    cv::cuda::multiply(a, cv::Scalar(1.0 / (static_cast<int>(scales_.size()) - 1)), a, 1, -1, stream_);
    cv::cuda::subtract(cv::Scalar(p.cut_off), a, a, cv::noArray(), -1, stream_);
    cv::cuda::multiply(a, cv::Scalar(p.gain), a, 1, -1, stream_);
    cv::cuda::exp(a, a, stream_);
    cv::cuda::add(a, one, a, cv::noArray(), -1, stream_);
    cv::cuda::divide(one, a, a, 1, -1, stream_);
    cv::cuda::multiply(b, a, c, 1, -1, stream_);
  }

  const cv::cuda::GpuMat& energy() {
    if (!have_energy_) {
      cv::cuda::magnitude(odd_magnitude(), even_, energy_, stream_);
      have_energy_ = true;
    }
    return energy_;
  }

  const cv::cuda::GpuMat& odd_magnitude() {
    if (!have_odd_) {
      cv::cuda::magnitude(ox_, oy_, odd_, stream_);
      have_odd_ = true;
    }
    return odd_;
  }

  /// @brief `atan2(y, x)` in radians from -pi to pi, as the CPU's `Polar::phase`.
  void angle(const cv::cuda::GpuMat& x, const cv::cuda::GpuMat& y, cv::cuda::GpuMat& out) {
    // phase gives 0 to 2 pi; fold what is above pi to the range of atan2.
    cv::cuda::phase(x, y, out, false, stream_);
    cv::cuda::compare(out, cv::Scalar(kPi), mask_, cv::CMP_GT, stream_);
    cv::cuda::subtract(out, cv::Scalar(2.0 * kPi), out, mask_, -1, stream_);
  }

  int device_;
  cv::cuda::Stream stream_ = cv::cuda::Stream::Null();  // of the last image
  StreamHandover handover_{};
  cv::Size image_{};
  cv::Size dft_{};
  bool swap_odd_ = false;
  cv::Ptr<cv::cuda::DFT> forward_{};
  cv::Ptr<cv::cuda::DFT> inverse_{};
  std::vector<DeviceScale> scales_{};
  std::optional<PhaseCongruencyParameters> congruency_{};  ///< @brief Set for a phase congruency bank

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
  cv::cuda::GpuMat sum_even_{};
  cv::cuda::GpuMat sum_ox_{};
  cv::cuda::GpuMat sum_oy_{};
  cv::cuda::GpuMat sum_amplitude_{};
  cv::cuda::GpuMat max_amplitude_{};
  cv::cuda::GpuMat amplitude_{};  ///< @brief The amplitude of one scale
  cv::cuda::GpuMat scratch_a_{};
  cv::cuda::GpuMat scratch_b_{};
  cv::cuda::GpuMat scratch_c_{};  ///< @brief Holds the phase congruency after `phase_congruency`
  cv::Mat host_amplitude_{};      ///< @brief The downloaded amplitude of the first scale
  float threshold_ = 0;
  bool have_congruency_ = false;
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
