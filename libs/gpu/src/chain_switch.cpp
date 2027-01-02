//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_support.hpp"
#include <gpu/detail/chain_switch.hpp>
#include <gpu/detail/device_line_chains.hpp>
#include <gpu/detail/device_view_check.hpp>
#include <gpu/lsd_chains.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace lsfm {

namespace {

constexpr int kLargestSide = std::numeric_limits<short>::max();

void check_threshold(const std::string& name, float value) {
  if (value > 0.F && value <= 1.F) return;
  throw std::invalid_argument("LsdChains needs " + name + " above 0 and at most 1, got " + std::to_string(value));
}

}  // namespace

std::string lsd_chains_operation() { return "lsd.chains"; }

namespace detail {

void check_chain_settings(const ChainSettings& settings) {
  check_threshold("nms_th_low", settings.low);
  check_threshold("nms_th_high", settings.high);
  if (settings.min_pixels < 2) {
    throw std::invalid_argument("LsdChains needs edge_min_pixels of at least 2, got " +
                                std::to_string(settings.min_pixels));
  }
  if (settings.max_gap < 0 || settings.max_gap > kLargestSide) {
    throw std::invalid_argument("LsdChains needs edge_max_gap from 0 to " + std::to_string(kLargestSide) + ", got " +
                                std::to_string(settings.max_gap));
  }
  if (!std::isfinite(settings.error_distance) || settings.error_distance < 0.F) {
    throw std::invalid_argument("LsdChains needs a finite split_error_distance of at least 0, got " +
                                std::to_string(settings.error_distance));
  }
  if (!is_chain_kernel(settings.kernel_size)) {
    throw std::invalid_argument("LsdChains needs a grad_kernel_size of 3, 5 or 7, got " +
                                std::to_string(settings.kernel_size));
  }
}

void check_chain_flags(int flags) {
  if ((flags & ~CC_CORNER_RULE) != 0) {
    throw std::invalid_argument("LsdChains knows no line_flags but 0 and " + std::to_string(CC_CORNER_RULE) +
                                ", the corner rule, got " + std::to_string(flags));
  }
}

void check_threshold_order(const ChainSettings& settings) {
  if (settings.high < settings.low) {
    throw std::invalid_argument("LsdChains got nms_th_high " + std::to_string(settings.high) + " below nms_th_low " +
                                std::to_string(settings.low));
  }
}

void check_detector_image(const cv::Mat& image) {
  if (image.empty() || image.dims != 2 || image.type() != CV_8UC1) {
    throw std::invalid_argument("LsdChains needs a 2-D CV_8UC1 image that is not empty");
  }
  if (image.rows > kLargestSide || image.cols > kLargestSide) {
    throw std::invalid_argument("LsdChains takes at most " + std::to_string(kLargestSide) + " rows and columns, got " +
                                std::to_string(image.cols) + "x" + std::to_string(image.rows));
  }
}

BackendChoice choose_chain_backend(const cv::Mat& image,
                                   const ChainSettings& settings,
                                   const BackendPolicy& policy,
                                   const BackendContext& context) {
  Workload work;
  work.operation = lsd_chains_operation();
  work.pixels = static_cast<std::uint64_t>(image.total());
  BackendChoice chosen = choose_backend(policy, work, context);
  if (chosen.backend == Backend::kCuda) {
    const auto taps = static_cast<std::size_t>(settings.kernel_size);
    if (std::optional<std::string> reason = reason_to_filter_on_cpu(image, taps)) {
      return BackendChoice{Backend::kCpu, std::move(*reason)};
    }
  }
  return chosen;
}

void check_detector_image(const DeviceImageView& image, int device) {
  check_device_image(image, device, "LsdChains");
  if (image.rows > kLargestSide || image.cols > kLargestSide) {
    throw std::invalid_argument("LsdChains takes at most " + std::to_string(kLargestSide) + " rows and columns, got " +
                                std::to_string(image.cols) + "x" + std::to_string(image.rows));
  }
}

BackendChoice choose_chain_backend(const DeviceImageView& image,
                                   const ChainSettings& settings,
                                   const BackendPolicy& policy,
                                   const BackendContext& context) {
  Workload work;
  work.operation = lsd_chains_operation();
  work.pixels = static_cast<std::uint64_t>(image.rows) * static_cast<std::uint64_t>(image.cols);
  work.on_device = true;
  BackendChoice chosen = choose_backend(policy, work, context);
  if (chosen.backend == Backend::kCuda) {
    const auto taps = static_cast<std::size_t>(settings.kernel_size);
    if (std::optional<std::string> reason = reason_to_filter_on_cpu(cv::Size(image.cols, image.rows), taps)) {
      return BackendChoice{Backend::kCpu, std::move(*reason)};
    }
  }
  return chosen;
}

BackendChoice device_failed(const std::exception& error) {
  return BackendChoice{Backend::kCpu, std::string("the device failed (") + error.what() + "); ran on the CPU"};
}

struct ChainSwitch::Impl {
  BackendPolicy policy;
  BackendContext context;
  std::unique_ptr<DeviceLineChains> device{};
  BackendChoice choice{};
  ChainGradient gradient{};
  bool on_device = false;  // whether the gradient of the last detection is still to be copied from `device`

  Impl(const BackendPolicy& p, const BackendContext& c) : policy(p), context(c) {
    choice.reason = "nothing detected yet";
  }
};

ChainSwitch::ChainSwitch(const BackendPolicy& policy, const BackendContext& context)
    : impl_(std::make_unique<Impl>(policy, context)) {}

ChainSwitch::~ChainSwitch() = default;

LineChains ChainSwitch::detect(const cv::Mat& image, const ChainSettings& settings, DeviceStream stream) {
  check_detector_image(image);
  check_chain_settings(settings);
  check_threshold_order(settings);

  Impl& impl = *impl_;
  forget();
  BackendChoice choice = choose_chain_backend(image, settings, impl.policy, impl.context);
  LineChains found;
  if (choice.backend == Backend::kCuda) {
    try {
      if (!impl.device) impl.device = std::make_unique<DeviceLineChains>(impl.policy.device);
      found = impl.device->detect(image, settings, nullptr, stream);
      impl.on_device = true;
    } catch (const std::exception& e) {
      // The device state may hold less than its bookkeeping says, so the next image starts with a new one.
      impl.device.reset();
      choice = device_failed(e);
    }
  }
  if (choice.backend == Backend::kCpu) found = detect_line_chains(image, settings, &impl.gradient);

  impl.choice = std::move(choice);
  return found;
}

LineChains ChainSwitch::detect(const DeviceImageView& image, const ChainSettings& settings, DeviceStream stream) {
  Impl& impl = *impl_;
  check_detector_image(image, impl.policy.device);
  check_chain_settings(settings);
  check_threshold_order(settings);

  forget();
  BackendChoice choice = choose_chain_backend(image, settings, impl.policy, impl.context);
  LineChains found;
  if (choice.backend == Backend::kCuda) {
    try {
      if (!impl.device) impl.device = std::make_unique<DeviceLineChains>(impl.policy.device);
      found = impl.device->detect(image, settings, nullptr, stream);
      impl.on_device = true;
    } catch (const std::exception& e) {
      impl.device.reset();
      choice = device_failed(e);
    }
  }
  if (choice.backend == Backend::kCpu) {
    found = detect_line_chains(download_device_image(image, stream), settings, &impl.gradient);
  }

  impl.choice = std::move(choice);
  return found;
}

DeviceLines ChainSwitch::detect_to_device(const cv::Mat& image, const ChainSettings& settings, DeviceStream stream) {
  check_detector_image(image);
  // A region of a larger image is detected as an image of its own, since the result holds no pixels around it.
  return run_on_device(image.isSubmatrix() ? image.clone() : image, image.size(), settings, stream);
}

DeviceLines ChainSwitch::detect_to_device(const DeviceImageView& image,
                                          const ChainSettings& settings,
                                          DeviceStream stream) {
  check_detector_image(image, impl_->policy.device);
  return run_on_device(image, cv::Size(image.cols, image.rows), settings, stream);
}

template <class Image>
DeviceLines ChainSwitch::run_on_device(const Image& image,
                                       cv::Size size,
                                       const ChainSettings& settings,
                                       DeviceStream stream) {
  check_chain_settings(settings);
  check_threshold_order(settings);
  Impl& impl = *impl_;
  forget();

  Workload work;
  work.operation = lsd_chains_operation();
  work.pixels = static_cast<std::uint64_t>(size.width) * static_cast<std::uint64_t>(size.height);
  work.on_device = true;  // the result is wanted there
  BackendChoice choice = choose_backend(impl.policy, work, impl.context);
  if (choice.backend == Backend::kCuda) {
    const auto taps = static_cast<std::size_t>(settings.kernel_size);
    if (std::optional<std::string> reason = reason_to_filter_on_cpu(size, taps)) {
      choice = BackendChoice{Backend::kCpu, std::move(*reason)};
    }
  }
  impl.choice = choice;
  if (choice.backend != Backend::kCuda) {
    throw std::runtime_error("LsdChains::detectToDevice needs a CUDA device: " + choice.reason);
  }
  try {
    if (!impl.device) impl.device = std::make_unique<DeviceLineChains>(impl.policy.device);
    return impl.device->detect_to_device(image, settings, stream);
  } catch (const std::exception& e) {
    impl.device.reset();
    impl.choice = device_failed(e);
    impl.choice.reason = std::string("the device failed (") + e.what() + ")";
    throw;
  }
}

const BackendChoice& ChainSwitch::choice() const { return impl_->choice; }

const ChainGradient& ChainSwitch::gradient() const {
  Impl& impl = *impl_;
  if (impl.on_device) {
    impl.gradient = impl.device->gradient();
    impl.on_device = false;
  }
  return impl.gradient;
}

void ChainSwitch::forget() {
  impl_->gradient = ChainGradient{};
  impl_->on_device = false;
}

}  // namespace detail
}  // namespace lsfm
