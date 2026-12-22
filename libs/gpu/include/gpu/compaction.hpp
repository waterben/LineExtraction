//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file compaction.hpp
/// @brief The nonzero pixels of a mask, listed in row-major order on a CUDA device.
///
/// The header names no CUDA type.

#pragma once

#include <opencv2/core.hpp>

#include <cstddef>
#include <memory_resource>
#include <vector>

namespace lsfm {

/// @brief List the nonzero pixels of a mask, computed on a CUDA device, in row-major order.
///
/// The mask is uploaded, compacted on the device and only the indices found are downloaded. The call uses the
/// default stream and leaves the calling thread's current device as it was.
///
/// @param mask A `CV_8UC1` host image. Padded rows and a region of a larger image are fine.
/// @param memory Device memory of `device`, typically a `DeviceMemoryPool` over `cuda_memory(device)`. It
/// serves the uploaded mask, the scratch memory and the result on the device, all freed to it before the call
/// returns, so that with a pool a repeated call of the same size allocates nothing upstream once the pool has
/// settled. Memory of the host or of another device is not allowed.
/// @param device The CUDA device's index.
/// @return The linear indices `row * mask.cols + col` of the nonzero pixels, ascending. An empty mask gives an
/// empty list, for which neither `memory` nor `device` is looked at.
/// @throws std::invalid_argument When the mask is not a two-dimensional `CV_8UC1` image, or has more than
/// `INT_MAX` pixels.
/// @throws std::out_of_range When the mask has pixels and `device` names no CUDA device, as no index does on a
/// machine without one and in a build without CUDA.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
[[nodiscard]] std::vector<std::size_t> device_nonzero_indices(const cv::Mat& mask,
                                                              std::pmr::memory_resource& memory,
                                                              int device = 0);

}  // namespace lsfm
