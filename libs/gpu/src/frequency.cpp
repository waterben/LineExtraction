//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_frequency.hpp"
#include <gpu/detail/frequency_bank.hpp>
#include <gpu/frequency.hpp>
#include <imgproc/quadratureLGF.hpp>

#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <stdexcept>
#include <utility>

namespace lsfm {

namespace {

using CpuQuadrature = QuadratureLGF<uchar, float>;

/// @brief Refuse a parameter the filter functions cannot use.
void require_positive(float value, const char* what) {
  if (!std::isfinite(value) || value <= 0.0F) {
    throw std::invalid_argument(std::string("SwitchedQuadratureLgf needs a positive and finite ") + what);
  }
}

QuadratureLgfSpec validated(const QuadratureLgfSpec& spec) {
  require_positive(spec.wavelength, "wavelength");
  require_positive(spec.sigma_on_f, "sigma_on_f");
  if (spec.sigma_on_f == 1.0F) {
    throw std::invalid_argument("SwitchedQuadratureLgf needs a sigma_on_f other than 1, whose logarithm is zero");
  }
  return spec;
}

}  // namespace

namespace detail {

FrequencyBank make_quadrature_lgf_bank(const cv::Size& image, const QuadratureLgfSpec& spec) {
  FrequencyBank bank;
  bank.image = image;
  bank.dft = cv::Size(cv::getOptimalDFTSize(image.width), cv::getOptimalDFTSize(image.height));

  cv::Mat_<float> even;
  cv::Mat_<std::complex<float>> hilbert;
  CpuQuadrature::createFilter(even, hilbert, bank.dft.height, bank.dft.width, spec.wavelength, spec.sigma_on_f);
  // The CPU multiplies the spectrum by the even filter and that product by the Hilbert filter.
  cv::Mat odd;
  multiplyComplex<float>(hilbert, even, odd);
  bank.scales.push_back(FrequencyScale{even, odd});
  return bank;
}

}  // namespace detail

struct SwitchedQuadratureLgf::Impl {
  QuadratureLgfSpec spec;
  BackendPolicy policy;
  BackendContext context;
  std::string operation = "frequency.quadrature_lgf.1";
  CpuQuadrature cpu;
  std::unique_ptr<detail::DeviceFrequency> device{};
  cv::Size bank_size{};  ///< The image size whose bank the device holds
  BackendChoice choice{};
  mutable std::array<cv::Mat, detail::kFrequencyResults> cache{};
  mutable std::array<bool, detail::kFrequencyResults> have{};

  Impl(const QuadratureLgfSpec& s, const BackendPolicy& p, const BackendContext& c)
      : spec(validated(s)), policy(p), context(c), cpu(spec.wavelength, spec.sigma_on_f) {
    choice.reason = "no image processed yet";
  }

  bool on_device() const { return choice.backend == Backend::kCuda; }

  /// @brief Download one result of the device operator the first time it is read.
  const cv::Mat& fetch(detail::FrequencyResult which) const {
    const auto index = static_cast<std::size_t>(which);
    if (!have[index]) {
      device->fetch(which, cache[index]);
      have[index] = true;
    }
    return cache[index];
  }
};

SwitchedQuadratureLgf::SwitchedQuadratureLgf(const QuadratureLgfSpec& spec, const BackendPolicy& policy)
    : SwitchedQuadratureLgf(spec, policy, BackendContext::detect(policy)) {}

SwitchedQuadratureLgf::SwitchedQuadratureLgf(const QuadratureLgfSpec& spec,
                                             const BackendPolicy& policy,
                                             const BackendContext& context)
    : Quadrature<uchar, float, float, float, float>(std::numeric_limits<uchar>::lowest(),
                                                    std::numeric_limits<uchar>::max()),
      impl_(std::make_unique<Impl>(spec, policy, context)) {}

SwitchedQuadratureLgf::~SwitchedQuadratureLgf() = default;

void SwitchedQuadratureLgf::process(const cv::Mat& img) {
  if (img.empty() || img.type() != CV_8UC1) {
    throw std::invalid_argument("SwitchedQuadratureLgf needs a non-empty single-channel 8-bit image");
  }
  Impl& impl = *impl_;
  impl.have.fill(false);
  // A download writes into an image of the same size, so release what a caller may still hold.
  impl.cache.fill(cv::Mat());

  Workload work;
  work.operation = impl.operation;
  work.pixels = static_cast<std::uint64_t>(img.total());
  BackendChoice choice = choose_backend(impl.policy, work, impl.context);
  if (choice.backend == Backend::kCuda) {
    try {
      if (!impl.device) {
        impl.bank_size = cv::Size();
        impl.device = detail::make_device_frequency(impl.policy.device);
      }
      if (impl.device) {
        // The bank is built and uploaded only when the image size changes.
        if (impl.bank_size != img.size()) {
          impl.device->set_bank(detail::make_quadrature_lgf_bank(img.size(), impl.spec));
          impl.bank_size = img.size();
        }
        impl.device->process(img);
        impl.choice = std::move(choice);
        return;
      }
      choice = BackendChoice{Backend::kCpu, "this build has no CUDA frequency filter"};
    } catch (const std::exception& e) {
      // A device error leaves no half-written result behind: the image runs on the CPU and says why. Destroying the
      // device state destroys its transform plans, and OpenCV ends the process when cuFFT reports an error there, so
      // a device that is lost altogether may not reach this fallback.
      impl.device.reset();
      choice = BackendChoice{Backend::kCpu, std::string("the device failed (") + e.what() + "); ran on the CPU"};
    }
  }
  impl.choice = std::move(choice);

  impl.cpu.process(img);
}

Backend SwitchedQuadratureLgf::backend() const { return impl_->choice.backend; }

const BackendChoice& SwitchedQuadratureLgf::choice() const { return impl_->choice; }

const QuadratureLgfSpec& SwitchedQuadratureLgf::spec() const { return impl_->spec; }

const std::string& SwitchedQuadratureLgf::operation() const { return impl_->operation; }

cv::Mat SwitchedQuadratureLgf::even() const {
  const Impl& impl = *impl_;
  return impl.on_device() ? impl.fetch(detail::FrequencyResult::kEven) : impl.cpu.even();
}

SwitchedQuadratureLgf::GradientRange SwitchedQuadratureLgf::evenRange() const { return impl_->cpu.evenRange(); }

cv::Mat SwitchedQuadratureLgf::odd() const {
  const Impl& impl = *impl_;
  return impl.on_device() ? impl.fetch(detail::FrequencyResult::kOdd) : impl.cpu.odd();
}

void SwitchedQuadratureLgf::odd(cv::Mat& ox, cv::Mat& oy) const {
  const Impl& impl = *impl_;
  if (impl.on_device()) {
    ox = impl.fetch(detail::FrequencyResult::kOddX);
    oy = impl.fetch(detail::FrequencyResult::kOddY);
    return;
  }
  impl.cpu.odd(ox, oy);
}

SwitchedQuadratureLgf::MagnitudeRange SwitchedQuadratureLgf::oddRange() const { return impl_->cpu.oddRange(); }

cv::Mat SwitchedQuadratureLgf::direction() const {
  const Impl& impl = *impl_;
  return impl.on_device() ? impl.fetch(detail::FrequencyResult::kDirection) : impl.cpu.direction();
}

SwitchedQuadratureLgf::DirectionRange SwitchedQuadratureLgf::directionRange() const {
  return impl_->cpu.directionRange();
}

cv::Mat SwitchedQuadratureLgf::energy() const {
  const Impl& impl = *impl_;
  return impl.on_device() ? impl.fetch(detail::FrequencyResult::kEnergy) : impl.cpu.energy();
}

SwitchedQuadratureLgf::EnergyRange SwitchedQuadratureLgf::energyRange() const { return impl_->cpu.energyRange(); }

cv::Mat SwitchedQuadratureLgf::phase() const {
  const Impl& impl = *impl_;
  return impl.on_device() ? impl.fetch(detail::FrequencyResult::kPhase) : impl.cpu.phase();
}

SwitchedQuadratureLgf::PhaseRange SwitchedQuadratureLgf::phaseRange() const { return impl_->cpu.phaseRange(); }

std::string SwitchedQuadratureLgf::name() const { return "switched_quadrature_lgf"; }

}  // namespace lsfm
