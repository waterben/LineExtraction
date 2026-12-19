//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_gradient.hpp"
#include <gpu/gradient.hpp>
#include <imgproc/derivative.hpp>
#include <imgproc/derivative_gradient.hpp>

#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <utility>
#include <variant>

namespace lsfm {

namespace {

using SobelGradient = DerivativeGradient<uchar, short, float, float, SobelDerivative>;
using ScharrGradient = DerivativeGradient<uchar, short, float, float, ScharrDerivative>;
using GaussianGradient = DerivativeGradient<uchar, short, float, float, GaussianDerivative>;

using CpuGradient = std::variant<SobelGradient, ScharrGradient, GaussianGradient>;

CpuGradient make_cpu_gradient(const GradientSpec& spec) {
  switch (spec.kind) {
    case GradientKind::kScharr:
      return CpuGradient(std::in_place_type<ScharrGradient>);
    case GradientKind::kGaussian:
      return CpuGradient(std::in_place_type<GaussianGradient>,
                         ValueManager::InitializerList{{"grad_kernel_size", Value(spec.kernel_size)},
                                                       {"grad_range", Value(spec.range)},
                                                       {"grad_scale", Value(spec.scale)}});
    case GradientKind::kSobel:
      break;
  }
  return CpuGradient(std::in_place_type<SobelGradient>,
                     ValueManager::InitializerList{{"grad_kernel_size", Value(spec.kernel_size)}});
}

/// @brief Apply a function to whichever gradient the variant holds.
template <class F>
decltype(auto) visit_cpu(const CpuGradient& gradient, F&& f) {
  return std::visit(std::forward<F>(f), gradient);
}

}  // namespace

std::string to_string(GradientKind kind) {
  switch (kind) {
    case GradientKind::kScharr:
      return "scharr";
    case GradientKind::kGaussian:
      return "gaussian";
    case GradientKind::kSobel:
      break;
  }
  return "sobel";
}

GradientKind parse_gradient_kind(const std::string& name) {
  std::string lower = name;
  std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return std::tolower(c); });
  if (lower == "sobel") return GradientKind::kSobel;
  if (lower == "scharr") return GradientKind::kScharr;
  if (lower == "gaussian") return GradientKind::kGaussian;
  throw std::invalid_argument("unknown gradient kind '" + name + "'; expected sobel, scharr or gaussian");
}

GradientKernels gradient_kernels(const GradientSpec& spec) {
  GradientKernels kernels;
  switch (spec.kind) {
    case GradientKind::kScharr: {
      const ScharrDerivative<uchar, short> derivative;
      kernels.derivative = derivative.derivativeKernel();
      kernels.smoothing = derivative.smoothingKernel();
      break;
    }
    case GradientKind::kGaussian: {
      const GaussianDerivative<uchar, short> derivative(spec.kernel_size, spec.range, spec.scale);
      kernels.derivative = derivative.derivativeKernel();
      kernels.smoothing = derivative.smoothingKernel();
      break;
    }
    case GradientKind::kSobel: {
      const SobelDerivative<uchar, short> derivative(spec.kernel_size);
      kernels.derivative = derivative.derivativeKernel();
      kernels.smoothing = derivative.smoothingKernel();
      break;
    }
  }
  return kernels;
}

std::string gradient_operation(const GradientSpec& spec) {
  return "gradient." + to_string(spec.kind) + "." + std::to_string(gradient_kernels(spec).derivative.total());
}

struct SwitchedGradient::Impl {
  GradientSpec spec;
  BackendPolicy policy;
  BackendContext context;
  std::string operation;
  std::size_t taps;
  CpuGradient cpu;
  std::unique_ptr<detail::DeviceGradient> device{};
  BackendChoice choice{};
  mutable cv::Mat gx{};
  mutable cv::Mat gy{};
  mutable cv::Mat mag{};
  mutable cv::Mat dir{};
  mutable bool have_gx = false;
  mutable bool have_gy = false;
  mutable bool have_mag = false;
  mutable bool have_dir = false;

  Impl(const GradientSpec& s, const BackendPolicy& p, const BackendContext& c)
      : spec(s),
        policy(p),
        context(c),
        operation(gradient_operation(s)),
        taps(gradient_kernels(s).derivative.total()),
        cpu(make_cpu_gradient(s)) {
    choice.reason = "no image processed yet";
  }

  bool on_device() const { return choice.backend == Backend::kCuda; }

  /// @brief Download one result of the device gradient the first time it is read.
  const cv::Mat& fetch(detail::DeviceResult which, cv::Mat& cache, bool& have) const {
    if (!have) {
      device->fetch(which, cache);
      have = true;
    }
    return cache;
  }
};

SwitchedGradient::SwitchedGradient(const GradientSpec& spec, const BackendPolicy& policy)
    : SwitchedGradient(spec, policy, BackendContext::detect(policy)) {}

SwitchedGradient::SwitchedGradient(const GradientSpec& spec, const BackendPolicy& policy, const BackendContext& context)
    : Gradient<uchar, short, float, float>(std::numeric_limits<uchar>::lowest(), std::numeric_limits<uchar>::max()),
      impl_(std::make_unique<Impl>(spec, policy, context)) {}

SwitchedGradient::~SwitchedGradient() = default;

void SwitchedGradient::process(const cv::Mat& img) {
  if (img.empty() || img.type() != CV_8UC1) {
    throw std::invalid_argument("SwitchedGradient needs a non-empty single-channel 8-bit image");
  }
  Impl& impl = *impl_;
  impl.have_gx = impl.have_gy = impl.have_mag = impl.have_dir = false;

  const std::size_t reach = impl.taps / 2;
  BackendChoice choice;
  if (impl.taps > static_cast<std::size_t>(kMaxGpuKernelTaps)) {
    choice = BackendChoice{Backend::kCpu, "the kernel has " + std::to_string(impl.taps) + " taps, more than the " +
                                              std::to_string(kMaxGpuKernelTaps) + " the GPU filters support"};
  } else if (img.isSubmatrix()) {
    // The CPU filters read the pixels around a region of interest from its parent image; an upload keeps
    // only the region, so the borders would differ.
    choice = BackendChoice{Backend::kCpu,
                           "the image is a region of a larger one, whose surrounding pixels the GPU cannot see"};
  } else if (static_cast<std::size_t>(std::min(img.rows, img.cols)) <= reach) {
    // The GPU filters reflect a border once, the CPU's reflect periodically; they agree only when the image is
    // larger than the kernel's reach.
    choice = BackendChoice{Backend::kCpu, "the image is not larger than the kernel's reach of " +
                                              std::to_string(reach) + " pixels, where the GPU border differs"};
  } else {
    Workload work;
    work.operation = impl.operation;
    work.pixels = static_cast<std::uint64_t>(img.total());
    choice = choose_backend(impl.policy, work, impl.context);
  }

  if (choice.backend == Backend::kCuda) {
    try {
      if (!impl.device) {
        const GradientKernels kernels = gradient_kernels(impl.spec);
        impl.device = detail::make_device_gradient(kernels.derivative, kernels.smoothing, impl.policy.device);
      }
      if (impl.device) {
        impl.device->process(img);
        impl.choice = std::move(choice);
        return;
      }
      choice = BackendChoice{Backend::kCpu, "this build has no CUDA gradient"};
    } catch (const std::exception& e) {
      // A device error leaves no half-written result behind: the image runs on the CPU and says why.
      impl.device.reset();
      choice = BackendChoice{Backend::kCpu, std::string("the device failed (") + e.what() + "); ran on the CPU"};
    }
  }
  impl.choice = std::move(choice);

  std::visit([&img](auto& gradient) { gradient.process(img); }, impl.cpu);
}

Backend SwitchedGradient::backend() const { return impl_->choice.backend; }

const BackendChoice& SwitchedGradient::choice() const { return impl_->choice; }

const GradientSpec& SwitchedGradient::spec() const { return impl_->spec; }

const std::string& SwitchedGradient::operation() const { return impl_->operation; }

cv::Mat SwitchedGradient::gx() const {
  const Impl& impl = *impl_;
  if (impl.on_device()) return impl.fetch(detail::DeviceResult::kGx, impl.gx, impl.have_gx);
  return visit_cpu(impl.cpu, [](const auto& gradient) { return gradient.gx(); });
}

cv::Mat SwitchedGradient::gy() const {
  const Impl& impl = *impl_;
  if (impl.on_device()) return impl.fetch(detail::DeviceResult::kGy, impl.gy, impl.have_gy);
  return visit_cpu(impl.cpu, [](const auto& gradient) { return gradient.gy(); });
}

void SwitchedGradient::directionals(cv::Mat& gx, cv::Mat& gy) const {
  gx = this->gx();
  gy = this->gy();
}

SwitchedGradient::GradientRange SwitchedGradient::gradientRange() const {
  return visit_cpu(impl_->cpu, [](const auto& gradient) { return gradient.gradientRange(); });
}

cv::Mat SwitchedGradient::magnitude() const {
  const Impl& impl = *impl_;
  if (impl.on_device()) return impl.fetch(detail::DeviceResult::kMagnitude, impl.mag, impl.have_mag);
  return visit_cpu(impl.cpu, [](const auto& gradient) { return gradient.magnitude(); });
}

SwitchedGradient::MagnitudeRange SwitchedGradient::magnitudeRange() const {
  return visit_cpu(impl_->cpu, [](const auto& gradient) { return gradient.magnitudeRange(); });
}

NormType SwitchedGradient::normType() const { return NormType::NORM_L2; }

cv::Mat SwitchedGradient::direction() const {
  const Impl& impl = *impl_;
  if (impl.on_device()) return impl.fetch(detail::DeviceResult::kDirection, impl.dir, impl.have_dir);
  return visit_cpu(impl.cpu, [](const auto& gradient) { return gradient.direction(); });
}

SwitchedGradient::DirectionRange SwitchedGradient::directionRange() const {
  return visit_cpu(impl_->cpu, [](const auto& gradient) { return gradient.directionRange(); });
}

std::string SwitchedGradient::name() const { return "switched_" + to_string(impl_->spec.kind); }

}  // namespace lsfm
