//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_edges.hpp"
#include "device_support.hpp"
#include "magnitude_kernel.hpp"
#include <gpu/detail/edge_stage.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace lsfm {
namespace detail {

namespace {

// tan(22.5 degrees) in 15-bit fixed point, and one more turn of 2^16: the largest factor lib_edge's non-maximum
// suppression multiplies a derivative with. Its products are `int`, so they are defined up to this response only.
constexpr int kLargestFactor = 13573 + 65536;
constexpr int kLargestResponse = std::numeric_limits<int>::max() / kLargestFactor;

/// @brief The largest absolute response of a derivative to an 8-bit image.
double largest_response(const cv::Mat& derivative, const cv::Mat& smoothing) {
  cv::Mat d;
  derivative.convertTo(d, CV_64F);
  const double positive = cv::sum(cv::max(d, 0.0))[0];
  const double negative = -cv::sum(cv::min(d, 0.0))[0];
  return std::numeric_limits<uchar>::max() * std::max(positive, negative) * cv::norm(smoothing, cv::NORM_L1);
}

bool same_kernel(const cv::Mat& a, const cv::Mat& b) {
  return a.size() == b.size() && a.type() == b.type() && cv::norm(a, b, cv::NORM_INF) == 0.0;
}

/// @brief Why an image has to run on the CPU, whatever the policy says.
std::optional<std::string> reason_for_cpu(const cv::Mat& img, const EdgeRequest& request) {
  if (img.empty() || img.type() != CV_8UC1) return "the image is not a non-empty single-channel 8-bit one";
  if (request.use_direction) return "es_use_dir is set, and the GPU suppresses with the derivatives only";
  if (request.border < 1) return "nms_border is " + std::to_string(request.border) + ", and the GPU needs at least 1";
  if (std::min(img.rows, img.cols) <= 2 * static_cast<std::int64_t>(request.border)) {
    return "nms_border leaves no pixel of the image";
  }
  if (auto reason = reason_to_filter_on_cpu(img, request.derivative_kernel.total())) return reason;
  const double response = largest_response(request.derivative_kernel, request.smoothing_kernel);
  if (response > kLargestResponse) {
    return "the derivative's response can reach " + std::to_string(static_cast<std::int64_t>(response)) +
           ", more than the " + std::to_string(kLargestResponse) + " the suppression is exact for";
  }
  return std::nullopt;
}

}  // namespace

struct EdgeStage::Impl {
  BackendPolicy policy{};
  BackendContext context = BackendContext::detect(BackendPolicy());
  BackendChoice choice{Backend::kCpu, "no image processed yet"};

  std::unique_ptr<DeviceEdges> device{};
  cv::Mat derivative_kernel{};  // the kernels `device` was created with
  cv::Mat smoothing_kernel{};

  int border = 1;
  cv::Mat direction_map{};
  std::vector<std::size_t> seeds{};

  // Downloaded when first read, and empty until then.
  mutable cv::Mat gx{};
  mutable cv::Mat gy{};
  mutable cv::Mat magnitude{};

  const cv::Mat& fetch(EdgeResult which, cv::Mat& cache) const {
    if (cache.empty()) device->fetch(which, cache);
    return cache;
  }

  /// @brief Ask the device about the last image; the CPU can answer as well, so a failure is a warning.
  /// @param what What the device is asked to do, for the warning.
  /// @param ask Asks it.
  /// @return False without a device that holds the last image, and when it failed.
  template <class ASK>
  bool ask_device(const char* what, const ASK& ask) const {
    if (choice.backend != Backend::kCuda || !device) return false;
    try {
      ask(*device);
      return true;
    } catch (const std::exception& e) {
      if (context.warner != nullptr) {
        context.warner->warn("edges-device-failed",
                             std::string("the device could not ") + what + " (" + e.what() + "); the CPU does it");
      }
      return false;
    }
  }

  /// @brief Run the device path; an exception leaves no result behind.
  /// @return False in a build without CUDA.
  bool run(const cv::Mat& img, const EdgeRequest& request) {
    if (!device || !same_kernel(derivative_kernel, request.derivative_kernel) ||
        !same_kernel(smoothing_kernel, request.smoothing_kernel)) {
      device = make_device_edges(request.derivative_kernel, request.smoothing_kernel, policy.device);
      if (!device) return false;
      derivative_kernel = request.derivative_kernel.clone();
      smoothing_kernel = request.smoothing_kernel.clone();
    }
    device->process(img, Suppression{request.low, request.high, request.border, request.directions}, direction_map,
                    seeds);
    border = request.border;
    return true;
  }
};

EdgeStage::EdgeStage() : impl_(std::make_unique<Impl>()) {}

EdgeStage::~EdgeStage() = default;

void EdgeStage::policy(const BackendPolicy& policy, const BackendContext& context) {
  // The device may be another one. The last image's results stay readable, so what is not downloaded yet is now.
  if (on_device()) {
    static_cast<void>(gx());
    static_cast<void>(gy());
    static_cast<void>(magnitude());
  }
  impl_->device.reset();
  impl_->policy = policy;
  impl_->context = context;
}

const BackendPolicy& EdgeStage::policy() const { return impl_->policy; }

bool EdgeStage::process(const cv::Mat& img, const EdgeRequest& request) {
  Impl& impl = *impl_;
  impl.gx.release();
  impl.gy.release();
  impl.magnitude.release();

  BackendChoice choice;
  if (std::optional<std::string> reason = reason_for_cpu(img, request)) {
    choice = BackendChoice{Backend::kCpu, *std::move(reason)};
  } else {
    Workload work;
    work.operation = "edges." + request.derivative + "." + std::to_string(request.derivative_kernel.total());
    work.pixels = static_cast<std::uint64_t>(img.total());
    choice = choose_backend(impl.policy, work, impl.context);
  }

  if (choice.backend == Backend::kCuda) {
    try {
      if (!impl.run(img, request)) choice = BackendChoice{Backend::kCpu, "this build has no CUDA edge source"};
    } catch (const std::exception& e) {
      // A device error leaves no half-written result behind: the image runs on the CPU and says why.
      impl.device.reset();
      choice = BackendChoice{Backend::kCpu, std::string("the device failed (") + e.what() + "); ran on the CPU"};
    }
  }
  impl.choice = std::move(choice);
  return on_device();
}

const BackendChoice& EdgeStage::choice() const { return impl_->choice; }

bool EdgeStage::on_device() const { return impl_->choice.backend == Backend::kCuda; }

const cv::Mat& EdgeStage::gx() const { return impl_->fetch(EdgeResult::kGx, impl_->gx); }

const cv::Mat& EdgeStage::gy() const { return impl_->fetch(EdgeResult::kGy, impl_->gy); }

const cv::Mat& EdgeStage::magnitude() const { return impl_->fetch(EdgeResult::kMagnitude, impl_->magnitude); }

double EdgeStage::magnitude_max() const {
  const int border = impl_->border;
  int device_max = 0;
  if (impl_->ask_device("find the largest magnitude",
                        [&](DeviceEdges& device) { device_max = device.magnitude_max(border); })) {
    return device_max;
  }
  const cv::Mat& mag = magnitude();
  double max = 0.0;
  cv::minMaxLoc(mag(cv::Range(border, mag.rows - border), cv::Range(border, mag.cols - border)), nullptr, &max);
  return max;
}

bool EdgeStage::histogram(double scale, bool single_precision, std::vector<std::size_t>& bins) const {
  if (bins.size() > static_cast<std::size_t>(kMaxDeviceBins) || !std::isfinite(scale) || scale <= 0.0) return false;
  return impl_->ask_device("count the magnitudes",
                           [&](DeviceEdges& device) { device.histogram(scale, single_precision, bins); });
}

bool EdgeStage::hysteresis(cv::Mat& out) const {
  return impl_->ask_device("link the edges", [&](DeviceEdges& device) { device.link(LinkedMap::kDirections, out); });
}

bool EdgeStage::hysteresis_binary(cv::Mat& out) const {
  return impl_->ask_device("link the edges", [&](DeviceEdges& device) { device.link(LinkedMap::kBinary, out); });
}

const cv::Mat& EdgeStage::direction_map() const { return impl_->direction_map; }

const std::vector<std::size_t>& EdgeStage::seeds() const { return impl_->seeds; }

}  // namespace detail
}  // namespace lsfm
