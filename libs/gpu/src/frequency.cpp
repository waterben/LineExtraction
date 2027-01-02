//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_frequency.hpp"
#include <gpu/detail/device_view_check.hpp>
#include <gpu/detail/frequency_bank.hpp>
#include <gpu/frequency.hpp>
#include <imgproc/pc_lgf.hpp>
#include <imgproc/pc_sqf.hpp>
#include <imgproc/quadratureLGF.hpp>
#include <utility/matlab_helpers.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <complex>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>

namespace lsfm {

namespace {

using CpuQuadrature = QuadratureLGF<uchar, float>;
using CpuLgf = PCLgf<uchar, float>;
using CpuSqf = PCSqf<uchar, float>;
using CpuSqfFilters = QuadratureSF<uchar, float>;
using CpuPhaseCongruency = std::variant<CpuLgf, CpuSqf>;

/// @brief Refuse a parameter the filter functions cannot use.
void require_positive(float value, const char* owner, const char* what) {
  if (!std::isfinite(value) || value <= 0.0F) {
    throw std::invalid_argument(std::string(owner) + " needs a positive and finite " + what);
  }
}

/// @brief Refuse a value of 1 where a filter or the noise estimate would divide by zero.
void require_not_one(float value, const char* owner, const char* what) {
  if (value == 1.0F) {
    throw std::invalid_argument(std::string(owner) + " needs a " + what + " other than 1, which divides by zero");
  }
}

QuadratureLgfSpec validated(const QuadratureLgfSpec& spec) {
  const char* owner = "SwitchedQuadratureLgf";
  require_positive(spec.wavelength, owner, "wavelength");
  require_positive(spec.sigma_on_f, owner, "sigma_on_f");
  require_not_one(spec.sigma_on_f, owner, "sigma_on_f");
  return spec;
}

PhaseCongruencySpec validated(const PhaseCongruencySpec& spec) {
  const char* owner = "SwitchedPhaseCongruency";
  // The range PCLgf and PCSqf take.
  if (spec.scales < 1 || spec.scales > 16) {
    throw std::invalid_argument(std::string(owner) + " needs 1 to 16 scales, got " + std::to_string(spec.scales));
  }
  if (spec.kind == PhaseCongruencyKind::kLgf) {
    require_positive(spec.min_wavelength, owner, "min_wavelength");
    require_positive(spec.wavelength_factor, owner, "wavelength_factor");
    require_not_one(spec.wavelength_factor, owner, "wavelength_factor");
    require_positive(spec.sigma_on_f, owner, "sigma_on_f");
    require_not_one(spec.sigma_on_f, owner, "sigma_on_f");
  } else {
    require_positive(spec.scale, owner, "scale");
    require_positive(spec.scale_factor, owner, "scale_factor");
    require_not_one(spec.scale_factor, owner, "scale_factor");
    require_positive(spec.kernel_spacing, owner, "kernel_spacing");
  }
  require_positive(spec.k, owner, "k");
  require_positive(spec.cut_off, owner, "cut_off");
  require_positive(spec.gain, owner, "gain");
  require_positive(spec.deviation_gain, owner, "deviation_gain");
  const double method = spec.noise_method;
  if (!std::isfinite(method) || (method < 0 && method != detail::kNoiseMedian && method != detail::kNoiseRayleigh)) {
    throw std::invalid_argument(
        std::string(owner) +
        " needs a noise_method of -1 (the median), -2 (the Rayleigh mode) or a fixed threshold of at least 0");
  }
  return spec;
}

/// @brief The CPU operator of a spec, built in place since the classes can be neither copied nor moved.
CpuPhaseCongruency make_cpu(const PhaseCongruencySpec& spec) {
  if (spec.kind == PhaseCongruencyKind::kLgf) {
    return CpuPhaseCongruency(std::in_place_type<CpuLgf>, spec.scales, spec.min_wavelength, spec.wavelength_factor,
                              spec.sigma_on_f, spec.k, spec.cut_off, spec.gain, spec.deviation_gain, spec.noise_method);
  }
  return CpuPhaseCongruency(std::in_place_type<CpuSqf>, spec.scale, spec.scale_factor, spec.kernel_spacing, spec.scales,
                            spec.k, spec.cut_off, spec.gain, spec.deviation_gain, spec.noise_method);
}

/// @brief The choice of an operator whose bank has too few scales for the device path.
std::optional<BackendChoice> too_few_scales(const PhaseCongruencySpec& spec) {
  if (spec.scales >= 2) return std::nullopt;
  return BackendChoice{Backend::kCpu, "the filter bank has " + std::to_string(spec.scales) +
                                          " scale, fewer than the 2 the frequency spread needs"};
}

/// @brief What the switched operators share: the choice per image, the device state and the downloaded results.
struct SwitchedState {
  BackendPolicy policy;
  BackendContext context;
  std::string operation;
  std::unique_ptr<detail::DeviceFrequency> device{};
  cv::Size bank_size{};  ///< The image size whose bank the device holds
  BackendChoice choice{};
  mutable std::array<cv::Mat, detail::kFrequencyResults> cache{};
  mutable std::array<bool, detail::kFrequencyResults> have{};

  SwitchedState(const BackendPolicy& p, const BackendContext& c, std::string op)
      : policy(p), context(c), operation(std::move(op)) {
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

  /// @brief Choose the backend for an image and run it on the device when that is the choice.
  /// @param size The size of the image, which was validated.
  /// @param on_device Whether the image is on the device already.
  /// @param cpu_only The choice of an operator that cannot run on a device, which the policy is then not asked about.
  /// @param make_bank Builds the filter bank of an image size.
  /// @param run Hands the image to the device operator.
  /// @return False when the image has to run on the CPU, which the caller does.
  template <class MakeBank, class Run>
  bool run_on_device(cv::Size size,
                     bool on_device_input,
                     std::optional<BackendChoice> cpu_only,
                     const MakeBank& make_bank,
                     const Run& run) {
    have.fill(false);
    // A download writes into an image of the same size, so release what a caller may still hold.
    cache.fill(cv::Mat());

    BackendChoice chosen;
    if (cpu_only) {
      chosen = std::move(*cpu_only);
    } else {
      Workload work;
      work.operation = operation;
      work.pixels = static_cast<std::uint64_t>(size.width) * static_cast<std::uint64_t>(size.height);
      work.on_device = on_device_input;
      chosen = choose_backend(policy, work, context);
    }
    if (chosen.backend == Backend::kCuda) {
      try {
        if (!device) {
          bank_size = cv::Size();
          device = detail::make_device_frequency(policy.device);
        }
        if (device) {
          // The bank is built and uploaded only when the image size changes.
          if (bank_size != size) {
            device->set_bank(make_bank(size));
            bank_size = size;
          }
          run(*device);
          choice = std::move(chosen);
          return true;
        }
        chosen = BackendChoice{Backend::kCpu, "this build has no CUDA frequency filter"};
      } catch (const std::exception& e) {
        // A device error leaves no half-written result behind: the image runs on the CPU and says why. Destroying the
        // device state destroys its transform plans, and OpenCV ends the process when cuFFT reports an error there,
        // so a device that is lost altogether may not reach this fallback.
        device.reset();
        chosen = BackendChoice{Backend::kCpu, std::string("the device failed (") + e.what() + "); ran on the CPU"};
      }
    }
    choice = std::move(chosen);
    return false;
  }
};

}  // namespace

std::string to_string(PhaseCongruencyKind kind) { return kind == PhaseCongruencyKind::kSqf ? "pc_sqf" : "pc_lgf"; }

PhaseCongruencyKind parse_phase_congruency_kind(const std::string& name) {
  std::string lower = name;
  std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return std::tolower(c); });
  if (lower == "pc_lgf") return PhaseCongruencyKind::kLgf;
  if (lower == "pc_sqf") return PhaseCongruencyKind::kSqf;
  throw std::invalid_argument("unknown phase congruency kind '" + name + "'; expected pc_lgf or pc_sqf");
}

std::string frequency_operation(const QuadratureLgfSpec&) { return "frequency.quadrature_lgf.1"; }

std::string frequency_operation(const PhaseCongruencySpec& spec) {
  return "frequency." + to_string(spec.kind) + "." + std::to_string(spec.scales);
}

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

FrequencyBank make_phase_congruency_bank(const cv::Size& image, const PhaseCongruencySpec& spec) {
  FrequencyBank bank;
  bank.image = image;
  bank.dft = cv::Size(cv::getOptimalDFTSize(image.width), cv::getOptimalDFTSize(image.height));

  PhaseCongruencyParameters parameters;
  parameters.k = spec.k;
  parameters.cut_off = spec.cut_off;
  parameters.gain = spec.gain;
  parameters.deviation_gain = spec.deviation_gain;

  const auto scales = static_cast<std::size_t>(spec.scales);
  if (spec.kind == PhaseCongruencyKind::kLgf) {
    std::vector<cv::Mat> even(scales);
    cv::Mat hilbert;
    CpuLgf::logGaborFilter(even.data(), hilbert, bank.dft.height, bank.dft.width, spec.min_wavelength,
                           spec.wavelength_factor, spec.sigma_on_f, spec.scales);
    for (const cv::Mat& filter : even) {
      // As for the quadrature filter: the CPU multiplies by the even filter and then by the Hilbert filter.
      cv::Mat odd;
      multiplyComplex<float>(hilbert, filter, odd);
      bank.scales.push_back(FrequencyScale{filter, odd});
    }
    parameters.scale_factor = spec.wavelength_factor;
    parameters.noise_method = spec.noise_method;
  } else {
    for (int s = 0; s != spec.scales; ++s) {
      const float scale = spec.scale + static_cast<float>(s);
      const cv::Mat even = ifftshift<float>(CpuSqfFilters::createFilter(
          bank.dft.height, bank.dft.width, spec.kernel_spacing, scale, spec.scale_factor, CpuSqfFilters::dopf));
      const cv::Mat odd = ifftshift<std::complex<float>>(CpuSqfFilters::createFilterC(
          bank.dft.height, bank.dft.width, spec.kernel_spacing, scale, spec.scale_factor, CpuSqfFilters::docpf));
      bank.scales.push_back(FrequencyScale{even, odd});
    }
    // PCSqf splits the odd response into y and x, in this order.
    bank.swap_odd = true;
    parameters.scale_factor = spec.scale_factor;
    // PCSqf keeps the noise method as a float.
    parameters.noise_method = static_cast<float>(spec.noise_method);
  }
  bank.congruency = parameters;
  return bank;
}

bool needs_first_amplitude(const PhaseCongruencyParameters& parameters) { return parameters.noise_method < 0; }

float noise_threshold(const cv::Mat& first_amplitude, int scales, const PhaseCongruencyParameters& parameters) {
  if (parameters.noise_method >= 0) return static_cast<float>(parameters.noise_method);

  const float tau = parameters.noise_method == kNoiseRayleigh
                        ? rayleighMode<float>(first_amplitude)
                        : median<float>(first_amplitude) / std::sqrt(std::log(4.0F));
  // The amplitude of the noise falls off geometrically over the scales.
  const float factor = parameters.scale_factor;
  const float total = tau * (1 - std::pow(1 / factor, static_cast<float>(scales))) / (1 - (1 / factor));
  const float mean = total * std::sqrt(static_cast<float>(CV_PI) / 2);
  const float deviation = total * std::sqrt((4 - static_cast<float>(CV_PI)) / 2);
  return mean + parameters.k * deviation;
}

}  // namespace detail

struct SwitchedQuadratureLgf::Impl {
  QuadratureLgfSpec spec;
  SwitchedState state;
  CpuQuadrature cpu;

  Impl(const QuadratureLgfSpec& s, const BackendPolicy& p, const BackendContext& c)
      : spec(validated(s)), state(p, c, frequency_operation(spec)), cpu(spec.wavelength, spec.sigma_on_f) {}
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

void SwitchedQuadratureLgf::process(const cv::Mat& img) { process(img, DeviceStream()); }

void SwitchedQuadratureLgf::process(const cv::Mat& img, DeviceStream stream) {
  if (img.empty() || img.type() != CV_8UC1) {
    throw std::invalid_argument("SwitchedQuadratureLgf needs a non-empty single-channel 8-bit image");
  }
  Impl& impl = *impl_;
  const auto make_bank = [&impl](const cv::Size& size) { return detail::make_quadrature_lgf_bank(size, impl.spec); };
  const auto run = [&](detail::DeviceFrequency& device) { device.process(img, stream); };
  if (!impl.state.run_on_device(img.size(), false, std::nullopt, make_bank, run)) impl.cpu.process(img);
}

void SwitchedQuadratureLgf::process(const DeviceImageView& img, DeviceStream stream) {
  Impl& impl = *impl_;
  detail::check_device_image(img, impl.state.policy.device, "SwitchedQuadratureLgf");
  const auto make_bank = [&impl](const cv::Size& size) { return detail::make_quadrature_lgf_bank(size, impl.spec); };
  const auto run = [&](detail::DeviceFrequency& device) { device.process(img, stream); };
  if (!impl.state.run_on_device(cv::Size(img.cols, img.rows), true, std::nullopt, make_bank, run)) {
    impl.cpu.process(detail::download_device_image(img, stream));
  }
}

Backend SwitchedQuadratureLgf::backend() const { return impl_->state.choice.backend; }

const BackendChoice& SwitchedQuadratureLgf::choice() const { return impl_->state.choice; }

const QuadratureLgfSpec& SwitchedQuadratureLgf::spec() const { return impl_->spec; }

const std::string& SwitchedQuadratureLgf::operation() const { return impl_->state.operation; }

cv::Mat SwitchedQuadratureLgf::even() const {
  const Impl& impl = *impl_;
  return impl.state.on_device() ? impl.state.fetch(detail::FrequencyResult::kEven) : impl.cpu.even();
}

SwitchedQuadratureLgf::GradientRange SwitchedQuadratureLgf::evenRange() const { return impl_->cpu.evenRange(); }

cv::Mat SwitchedQuadratureLgf::odd() const {
  const Impl& impl = *impl_;
  return impl.state.on_device() ? impl.state.fetch(detail::FrequencyResult::kOdd) : impl.cpu.odd();
}

void SwitchedQuadratureLgf::odd(cv::Mat& ox, cv::Mat& oy) const {
  const Impl& impl = *impl_;
  if (impl.state.on_device()) {
    ox = impl.state.fetch(detail::FrequencyResult::kOddX);
    oy = impl.state.fetch(detail::FrequencyResult::kOddY);
    return;
  }
  impl.cpu.odd(ox, oy);
}

SwitchedQuadratureLgf::MagnitudeRange SwitchedQuadratureLgf::oddRange() const { return impl_->cpu.oddRange(); }

cv::Mat SwitchedQuadratureLgf::direction() const {
  const Impl& impl = *impl_;
  return impl.state.on_device() ? impl.state.fetch(detail::FrequencyResult::kDirection) : impl.cpu.direction();
}

SwitchedQuadratureLgf::DirectionRange SwitchedQuadratureLgf::directionRange() const {
  return impl_->cpu.directionRange();
}

cv::Mat SwitchedQuadratureLgf::energy() const {
  const Impl& impl = *impl_;
  return impl.state.on_device() ? impl.state.fetch(detail::FrequencyResult::kEnergy) : impl.cpu.energy();
}

SwitchedQuadratureLgf::EnergyRange SwitchedQuadratureLgf::energyRange() const { return impl_->cpu.energyRange(); }

cv::Mat SwitchedQuadratureLgf::phase() const {
  const Impl& impl = *impl_;
  return impl.state.on_device() ? impl.state.fetch(detail::FrequencyResult::kPhase) : impl.cpu.phase();
}

SwitchedQuadratureLgf::PhaseRange SwitchedQuadratureLgf::phaseRange() const { return impl_->cpu.phaseRange(); }

std::string SwitchedQuadratureLgf::name() const { return "switched_quadrature_lgf"; }

struct SwitchedPhaseCongruency::Impl {
  PhaseCongruencySpec spec;
  SwitchedState state;
  CpuPhaseCongruency cpu;

  Impl(const PhaseCongruencySpec& s, const BackendPolicy& p, const BackendContext& c)
      : spec(validated(s)), state(p, c, frequency_operation(spec)), cpu(make_cpu(spec)) {}

  /// @brief The CPU operator as the quadrature filter both classes are.
  const QuadratureI<uchar, float, float, float, float>& filter() const {
    return std::visit([](const auto& op) -> const QuadratureI<uchar, float, float, float, float>& { return op; }, cpu);
  }
};

SwitchedPhaseCongruency::SwitchedPhaseCongruency(const PhaseCongruencySpec& spec, const BackendPolicy& policy)
    : SwitchedPhaseCongruency(spec, policy, BackendContext::detect(policy)) {}

SwitchedPhaseCongruency::SwitchedPhaseCongruency(const PhaseCongruencySpec& spec,
                                                 const BackendPolicy& policy,
                                                 const BackendContext& context)
    : PhaseCongruency<uchar, float, float, float, float>(std::numeric_limits<uchar>::lowest(),
                                                         std::numeric_limits<uchar>::max()),
      impl_(std::make_unique<Impl>(spec, policy, context)) {}

SwitchedPhaseCongruency::~SwitchedPhaseCongruency() = default;

void SwitchedPhaseCongruency::process(const cv::Mat& img) { process(img, DeviceStream()); }

void SwitchedPhaseCongruency::process(const cv::Mat& img, DeviceStream stream) {
  if (img.empty() || img.type() != CV_8UC1) {
    throw std::invalid_argument("SwitchedPhaseCongruency needs a non-empty single-channel 8-bit image");
  }
  Impl& impl = *impl_;
  const auto make_bank = [&impl](const cv::Size& size) { return detail::make_phase_congruency_bank(size, impl.spec); };
  const auto run = [&](detail::DeviceFrequency& device) { device.process(img, stream); };
  if (!impl.state.run_on_device(img.size(), false, too_few_scales(impl.spec), make_bank, run)) {
    std::visit([&img](auto& op) { op.process(img); }, impl.cpu);
  }
}

void SwitchedPhaseCongruency::process(const DeviceImageView& img, DeviceStream stream) {
  Impl& impl = *impl_;
  detail::check_device_image(img, impl.state.policy.device, "SwitchedPhaseCongruency");
  const auto make_bank = [&impl](const cv::Size& size) { return detail::make_phase_congruency_bank(size, impl.spec); };
  const auto run = [&](detail::DeviceFrequency& device) { device.process(img, stream); };
  if (!impl.state.run_on_device(cv::Size(img.cols, img.rows), true, too_few_scales(impl.spec), make_bank, run)) {
    const cv::Mat host = detail::download_device_image(img, stream);
    std::visit([&host](auto& op) { op.process(host); }, impl.cpu);
  }
}

Backend SwitchedPhaseCongruency::backend() const { return impl_->state.choice.backend; }

const BackendChoice& SwitchedPhaseCongruency::choice() const { return impl_->state.choice; }

const PhaseCongruencySpec& SwitchedPhaseCongruency::spec() const { return impl_->spec; }

const std::string& SwitchedPhaseCongruency::operation() const { return impl_->state.operation; }

cv::Mat SwitchedPhaseCongruency::even() const {
  const Impl& impl = *impl_;
  return impl.state.on_device() ? impl.state.fetch(detail::FrequencyResult::kEven) : impl.filter().even();
}

SwitchedPhaseCongruency::GradientRange SwitchedPhaseCongruency::evenRange() const {
  return impl_->filter().evenRange();
}

cv::Mat SwitchedPhaseCongruency::odd() const {
  const Impl& impl = *impl_;
  return impl.state.on_device() ? impl.state.fetch(detail::FrequencyResult::kOdd) : impl.filter().odd();
}

void SwitchedPhaseCongruency::odd(cv::Mat& ox, cv::Mat& oy) const {
  const Impl& impl = *impl_;
  if (impl.state.on_device()) {
    ox = impl.state.fetch(detail::FrequencyResult::kOddX);
    oy = impl.state.fetch(detail::FrequencyResult::kOddY);
    return;
  }
  impl.filter().odd(ox, oy);
}

SwitchedPhaseCongruency::MagnitudeRange SwitchedPhaseCongruency::oddRange() const { return impl_->filter().oddRange(); }

cv::Mat SwitchedPhaseCongruency::direction() const {
  const Impl& impl = *impl_;
  return impl.state.on_device() ? impl.state.fetch(detail::FrequencyResult::kDirection) : impl.filter().direction();
}

SwitchedPhaseCongruency::DirectionRange SwitchedPhaseCongruency::directionRange() const {
  return impl_->filter().directionRange();
}

cv::Mat SwitchedPhaseCongruency::energy() const {
  const Impl& impl = *impl_;
  return impl.state.on_device() ? impl.state.fetch(detail::FrequencyResult::kEnergy) : impl.filter().energy();
}

SwitchedPhaseCongruency::EnergyRange SwitchedPhaseCongruency::energyRange() const {
  return impl_->filter().energyRange();
}

cv::Mat SwitchedPhaseCongruency::phase() const {
  const Impl& impl = *impl_;
  return impl.state.on_device() ? impl.state.fetch(detail::FrequencyResult::kPhase) : impl.filter().phase();
}

SwitchedPhaseCongruency::PhaseRange SwitchedPhaseCongruency::phaseRange() const { return impl_->filter().phaseRange(); }

cv::Mat SwitchedPhaseCongruency::phaseCongruency() const {
  const Impl& impl = *impl_;
  if (impl.state.on_device()) return impl.state.fetch(detail::FrequencyResult::kPhaseCongruency);
  return std::visit([](const auto& op) { return op.phaseCongruency(); }, impl.cpu);
}

std::string SwitchedPhaseCongruency::name() const { return "switched_" + to_string(impl_->spec.kind); }

}  // namespace lsfm
