//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_support.hpp"

#include <gpu/gradient.hpp>

#include <algorithm>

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

}  // namespace detail
}  // namespace lsfm
