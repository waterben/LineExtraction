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
#include <opencv2/core/utility.hpp>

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
constexpr int kLargestSuppressedResponse = std::numeric_limits<int>::max() / kLargestFactor;

// Without a suppression, a derivative has to fit `short`: two saturated ones of -32768 overflow the `int` of their
// squared magnitude.
constexpr int kLargestSquaredResponse = std::numeric_limits<short>::max();

// OpenCV sums the products of a Laplacian in `float`, which is exact up to this response of integral weights.
constexpr int kLargestExactResponse = 1 << 24;

// The most rows of a Laplacian OpenCV still correlates without a DFT, which rounds: below 130 weights with SSE3 and
// below 50 otherwise.
int largest_laplace_size() { return cv::checkHardwareSupport(CV_CPU_SSE3) ? kMaxLaplaceSize : 7; }

/// @brief The largest absolute response of a filter to an 8-bit image.
double largest_response(const cv::Mat& kernel) {
  cv::Mat k;
  kernel.convertTo(k, CV_64F);
  const double positive = cv::sum(cv::max(k, 0.0))[0];
  const double negative = -cv::sum(cv::min(k, 0.0))[0];
  return std::numeric_limits<uchar>::max() * std::max(positive, negative);
}

/// @brief Why a filter's response is too large for the device to give the CPU's result.
std::optional<std::string> reason_for_response(const char* filter, double response, int largest) {
  if (response <= largest) return std::nullopt;
  return std::string("the ") + filter + "'s response can reach " + std::to_string(static_cast<std::int64_t>(response)) +
         ", more than the " + std::to_string(largest) + " the edges are exact for";
}

bool same_kernel(const cv::Mat& a, const cv::Mat& b) {
  return a.size() == b.size() && a.type() == b.type() && cv::norm(a, b, cv::NORM_INF) == 0.0;
}

/// @brief Why the Laplacian of an image has to run on the CPU.
std::optional<std::string> reason_for_cpu(const cv::Mat& img, const CrossingRequest& crossing) {
  const int size = crossing.kernel.rows;
  const int largest = largest_laplace_size();
  if (size > largest || size != crossing.kernel.cols) {
    return "the Laplacian has " + std::to_string(size) + "x" + std::to_string(crossing.kernel.cols) +
           " weights, and the GPU takes a square of up to " + std::to_string(largest) + "x" + std::to_string(largest);
  }
  if (auto reason = reason_to_filter_on_cpu(img, static_cast<std::size_t>(size))) return reason;
  return reason_for_response("Laplacian", largest_response(crossing.kernel), kLargestExactResponse);
}

/// @brief Why an image has to run on the CPU, whatever the policy says.
std::optional<std::string> reason_for_cpu(const cv::Mat& img, const EdgeRequest& request) {
  if (img.empty() || img.type() != CV_8UC1) return "the image is not a non-empty single-channel 8-bit one";
  if (request.use_direction) {
    return request.crossing ? "es_dir_ops is 2, and the GPU searches with the derivatives only"
                            : "es_use_dir is set, and the GPU suppresses with the derivatives only";
  }
  // Without the gradient, a crossing is checked against the pixel after next.
  const int smallest_border = request.crossing && !request.crossing->along_gradient ? 2 : 1;
  if (request.border < smallest_border) {
    return "nms_border is " + std::to_string(request.border) + ", and the GPU needs at least " +
           std::to_string(smallest_border);
  }
  if (std::min(img.rows, img.cols) <= 2 * static_cast<std::int64_t>(request.border)) {
    return "nms_border leaves no pixel of the image";
  }
  if (auto reason = reason_to_filter_on_cpu(img, request.derivative_kernel.total())) return reason;
  const double response = largest_response(request.derivative_kernel) * cv::norm(request.smoothing_kernel, cv::NORM_L1);
  if (auto reason = reason_for_response("derivative", response,
                                        request.crossing ? kLargestSquaredResponse : kLargestSuppressedResponse)) {
    return reason;
  }
  return request.crossing ? reason_for_cpu(img, *request.crossing) : std::nullopt;
}

LaplaceWeights weights_of(const cv::Mat& kernel) {
  LaplaceWeights weights;
  weights.size = kernel.rows;
  kernel.convertTo(cv::Mat(kernel.size(), CV_32SC1, static_cast<int*>(weights.values)), CV_32S);
  return weights;
}

}  // namespace

std::string edge_operation(const EdgeRequest& request) {
  std::string name = "edges." + request.derivative + "." + std::to_string(request.derivative_kernel.total());
  if (request.crossing) name += "." + request.crossing->laplace + "." + std::to_string(request.crossing->kernel.rows);
  return name;
}

struct EdgeStage::Impl {
  BackendPolicy policy{};
  std::optional<BackendContext> context{};  // detected with the first image where the caller gave none
  BackendChoice choice{Backend::kCpu, "no image processed yet"};

  std::unique_ptr<DeviceEdges> device{};
  cv::Mat derivative_kernel{};  // the kernels `device` was created with
  cv::Mat smoothing_kernel{};

  int border = 1;  // the frame `magnitude_max` leaves out
  bool has_laplace = false;
  cv::Mat direction_map{};
  std::vector<std::size_t> seeds{};

  // Downloaded when first read, and empty until then.
  mutable cv::Mat gx{};
  mutable cv::Mat gy{};
  mutable cv::Mat magnitude{};
  mutable cv::Mat laplace{};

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
      if (context && context->warner != nullptr) {
        context->warner->warn("edges-device-failed",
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
    if (request.crossing) {
      const CrossingSearch search{request.low,
                                  request.high,
                                  request.border,
                                  request.directions,
                                  request.crossing->nearest,
                                  request.crossing->single_precision};
      device->process_crossings(img, weights_of(request.crossing->kernel), search, request.crossing->along_gradient,
                                direction_map, seeds);
    } else {
      device->process(img, Suppression{request.low, request.high, request.border, request.directions}, direction_map,
                      seeds);
    }
    border = request.crossing ? 0 : request.border;
    has_laplace = request.crossing.has_value();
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
    static_cast<void>(laplace());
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
  impl.laplace.release();

  BackendChoice choice;
  if (std::optional<std::string> reason = reason_for_cpu(img, request)) {
    choice = BackendChoice{Backend::kCpu, *std::move(reason)};
  } else {
    Workload work;
    work.operation = edge_operation(request);
    work.pixels = static_cast<std::uint64_t>(img.total());
    if (!impl.context) impl.context = BackendContext::detect(impl.policy);
    choice = choose_backend(impl.policy, work, *impl.context);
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

const cv::Mat& EdgeStage::laplace() const {
  return impl_->has_laplace ? impl_->fetch(EdgeResult::kLaplace, impl_->laplace) : impl_->laplace;
}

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
