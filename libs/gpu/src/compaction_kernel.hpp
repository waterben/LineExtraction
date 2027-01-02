//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file compaction_kernel.hpp
/// @brief The CUDA side of the mask compaction, behind an interface that names no CUDA type.

#pragma once

#include <cstddef>
#include <memory_resource>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief List the nonzero pixels of a mask held on the device, in row-major order.
///
/// Runs on the calling thread's current device and the default stream, and returns when the list is written.
///
/// @param mask Device memory of the current device: `rows` rows of `cols` bytes, `step` bytes apart.
/// @param step The distance between two rows in bytes.
/// @param rows The number of rows.
/// @param cols The number of columns; `rows * cols` is at most `INT_MAX`.
/// @param memory Device memory of the current device, for the scratch memory.
/// @param[out] out Device memory with room for `rows * cols` ints: the linear indices `row * cols + col` of the
/// nonzero pixels, ascending.
/// @return The number of indices written.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
[[nodiscard]] std::size_t compact_nonzero(
    const unsigned char* mask, std::size_t step, int rows, int cols, std::pmr::memory_resource& memory, int* out);

/// @brief Upload a host mask to a device, list its nonzero pixels there and download the list.
///
/// @param mask Host memory: `rows` rows of `cols` bytes, `step` bytes apart.
/// @param step The distance between two rows in bytes.
/// @param rows The number of rows, at least 1.
/// @param cols The number of columns, at least 1; `rows * cols` is at most `INT_MAX`.
/// @param memory Device memory of `device`, for the mask, the scratch memory and the list.
/// @param device The CUDA device index; the current device is left as it was.
/// @return The linear indices `row * cols + col` of the nonzero pixels, ascending.
/// @throws std::out_of_range When `device` names no CUDA device.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
[[nodiscard]] std::vector<std::size_t> nonzero_indices_on_device(
    const unsigned char* mask, std::size_t step, int rows, int cols, std::pmr::memory_resource& memory, int device);

}  // namespace detail
}  // namespace lsfm
