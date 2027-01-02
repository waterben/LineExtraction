//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_support.hpp"

#include <gpu/gradient.hpp>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <limits>

namespace lsfm {
namespace detail {

namespace {

// One of the two backends sums the products of a filter in `float`: the device for a derivative, OpenCV for a
// Laplacian. With whole weights that is exact up to this response.
constexpr int kLargestExactResponse = 1 << 24;

constexpr double kLargestPixel = std::numeric_limits<uchar>::max();

}  // namespace

std::optional<std::string> reason_to_filter_on_cpu(const cv::Mat& img, std::size_t taps) {
  if (taps <= static_cast<std::size_t>(kMaxGpuKernelTaps) && img.isSubmatrix()) {
    // The CPU filters read the pixels around a region of interest from its parent image; an upload keeps
    // only the region, so the borders would differ.
    return "the image is a region of a larger one, whose surrounding pixels the GPU cannot see";
  }
  return reason_to_filter_on_cpu(img.size(), taps);
}

std::optional<std::string> reason_to_filter_on_cpu(const cv::Size& size, std::size_t taps) {
  if (taps > static_cast<std::size_t>(kMaxGpuKernelTaps)) {
    return "the kernel has " + std::to_string(taps) + " taps, more than the " + std::to_string(kMaxGpuKernelTaps) +
           " the GPU filters support";
  }
  const std::size_t reach = taps / 2;
  if (static_cast<std::size_t>(std::min(size.width, size.height)) <= reach) {
    // The GPU filters reflect a border once, the CPU's reflect periodically; they agree only when the image is
    // larger than the kernel's reach.
    return "the image is not larger than the kernel's reach of " + std::to_string(reach) +
           " pixels, where the GPU border differs";
  }
  return std::nullopt;
}

std::optional<std::string> reason_for_response(const std::string& filter, double response) {
  if (response <= kLargestExactResponse) return std::nullopt;
  return "the " + filter + "'s response can reach " + std::to_string(static_cast<std::int64_t>(response)) +
         ", more than the " + std::to_string(kLargestExactResponse) + " up to which the backends agree";
}

namespace {

/// @brief True for a whole number but for the rounding of the `float` weights it was computed from.
bool is_whole(double value) {
  return std::abs(value - std::round(value)) <= 4.0 * FLT_EPSILON * std::max(1.0, std::abs(value));
}

/// @brief The smallest absolute weight of a kernel but for zeros, or 0 where another one is no multiple of it.
double weight_unit(const cv::Mat_<double>& kernel) {
  double unit = 0;
  for (const double weight : kernel) {
    if (weight != 0 && (unit == 0 || std::abs(weight) < unit)) unit = std::abs(weight);
  }
  return std::all_of(kernel.begin(), kernel.end(), [unit](double weight) { return is_whole(weight / unit); }) ? unit
                                                                                                              : 0.0;
}

/// @brief True where every weight is exactly a whole number.
bool has_whole_weights(const cv::Mat_<double>& kernel) {
  return std::all_of(kernel.begin(), kernel.end(), [](double weight) { return weight == std::round(weight); });
}

}  // namespace

std::optional<std::string> reason_to_derive_on_cpu(const cv::Mat& derivative, const cv::Mat& smoothing) {
  cv::Mat_<double> d;
  cv::Mat_<double> s;
  derivative.convertTo(d, CV_64F);
  smoothing.convertTo(s, CV_64F);
  const double positive = cv::sum(cv::max(d, 0.0))[0];
  const double negative = -cv::sum(cv::min(d, 0.0))[0];
  const double sum = cv::norm(s, cv::NORM_L1);
  if (auto reason = reason_for_response("derivative", kLargestPixel * std::max(positive, negative) * sum)) {
    return reason;
  }
  if (has_whole_weights(d) && has_whole_weights(s)) return std::nullopt;

  // Every response is a whole multiple of the unit. If n units are 1 and n is odd, no multiple comes closer to the
  // middle of two whole numbers than half a unit; if n is even, some lie on it.
  const double unit = weight_unit(d) * weight_unit(s);
  const double units_per_step = unit > 0 ? 1.0 / unit : 0.0;
  const bool keeps_away = is_whole(units_per_step) && std::fmod(std::round(units_per_step), 2.0) == 1.0;
  const double gap = keeps_away ? unit / 2 : 0.0;

  // Each filter rounds its weights, a product per tap and a sum per tap, relative to the sum of absolute values.
  const double largest = kLargestPixel * (positive + negative) * sum;
  const double roundings = static_cast<double>(derivative.total() + smoothing.total()) + 4.0;
  if (largest * roundings * FLT_EPSILON / 2 < gap) return std::nullopt;
  return "the derivative's kernels have fractions, and a response can lie halfway between two whole numbers, which the "
         "GPU may round to the other one";
}

}  // namespace detail
}  // namespace lsfm
