//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_support.hpp"

#include <gpu/gradient.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace lsfm {
namespace detail {

std::optional<std::string> reason_to_filter_on_cpu(const cv::Mat& img, std::size_t taps) {
  if (taps > static_cast<std::size_t>(kMaxGpuKernelTaps)) {
    return "the kernel has " + std::to_string(taps) + " taps, more than the " + std::to_string(kMaxGpuKernelTaps) +
           " the GPU filters support";
  }
  if (img.isSubmatrix()) {
    // The CPU filters read the pixels around a region of interest from its parent image; an upload keeps
    // only the region, so the borders would differ.
    return "the image is a region of a larger one, whose surrounding pixels the GPU cannot see";
  }
  const std::size_t reach = taps / 2;
  if (static_cast<std::size_t>(std::min(img.rows, img.cols)) <= reach) {
    // The GPU filters reflect a border once, the CPU's reflect periodically; they agree only when the image is
    // larger than the kernel's reach.
    return "the image is not larger than the kernel's reach of " + std::to_string(reach) +
           " pixels, where the GPU border differs";
  }
  return std::nullopt;
}

namespace {

/// @brief The smallest absolute weight of a kernel but for zeros, and whether all others are whole multiples of it.
struct WeightUnit {
  double size = 0;
  bool divides_all = true;

  explicit WeightUnit(const cv::Mat_<double>& kernel) {
    for (const double weight : kernel) {
      if (weight != 0 && (size == 0 || std::abs(weight) < size)) size = std::abs(weight);
    }
    for (const double weight : kernel) divides_all = divides_all && is_whole(weight / size);
  }

  static bool is_whole(double value) { return std::abs(value - std::round(value)) <= 1e-3; }
};

}  // namespace

std::optional<std::string> reason_to_round_on_cpu(const cv::Mat& derivative, const cv::Mat& smoothing) {
  if (derivative.depth() < CV_32F && smoothing.depth() < CV_32F) return std::nullopt;
  cv::Mat_<double> d;
  cv::Mat_<double> s;
  derivative.convertTo(d, CV_64F);
  smoothing.convertTo(s, CV_64F);
  const WeightUnit d_unit(d);
  const WeightUnit s_unit(s);

  // Every response is a whole multiple of the unit. If n units are 1 and n is odd, no multiple comes closer to the
  // middle of two whole numbers than half a unit; if n is even, some lie on it.
  const double unit = d_unit.size * s_unit.size;
  const double units_per_step = 1.0 / unit;
  const bool on_grid = d_unit.divides_all && s_unit.divides_all && WeightUnit::is_whole(units_per_step);
  const double gap = on_grid && std::fmod(std::round(units_per_step), 2.0) == 1.0 ? unit / 2 : 0.0;

  // Each filter rounds its weights, a product per tap and a sum per tap, relative to the sum of absolute values.
  const double largest = std::numeric_limits<uchar>::max() * cv::norm(d, cv::NORM_L1) * cv::norm(s, cv::NORM_L1);
  const double roundings = static_cast<double>(derivative.total() + smoothing.total()) + 4.0;
  if (largest * roundings * std::numeric_limits<float>::epsilon() / 2 < gap) return std::nullopt;
  return "the derivative's kernels have fractions, and a response can lie halfway between two whole numbers, which the "
         "GPU may round to the other one";
}

}  // namespace detail
}  // namespace lsfm
