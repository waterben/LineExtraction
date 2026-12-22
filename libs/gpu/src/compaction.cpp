//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "gpu/compaction.hpp"

#include "compaction_kernel.hpp"

#include <limits>
#include <stdexcept>
#include <string>

namespace lsfm {

std::vector<std::size_t> device_nonzero_indices(const cv::Mat& mask,
                                                [[maybe_unused]] std::pmr::memory_resource& memory,
                                                [[maybe_unused]] int device) {
  // The arguments are checked before CUDA is touched, so a wrong mask is refused alike on every machine.
  if (mask.dims > 2 || mask.type() != CV_8UC1) {
    throw std::invalid_argument("device_nonzero_indices: the mask must be a two-dimensional CV_8UC1 image");
  }
  if (mask.total() > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    throw std::invalid_argument("device_nonzero_indices: the mask has " + std::to_string(mask.total()) +
                                " pixels, more than INT_MAX");
  }
  if (mask.empty()) return {};
#if defined(LSFM_WITH_CUDA)
  return detail::nonzero_indices_on_device(mask.ptr(), mask.step[0], mask.rows, mask.cols, memory, device);
#else
  // No device exists here, so the index is refused as on a machine that has none.
  throw std::out_of_range("device_nonzero_indices: no CUDA device " + std::to_string(device) +
                          ", this build has no CUDA");
#endif
}

}  // namespace lsfm
