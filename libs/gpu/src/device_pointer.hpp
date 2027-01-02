//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_pointer.hpp
/// @brief Where a pointer points to.

#pragma once

namespace lsfm {
namespace detail {

/// @brief The device whose memory a pointer points into.
/// @param data The pointer.
/// @return The device's index, or -1 for host memory, a pointer CUDA does not know and any CUDA error.
[[nodiscard]] int device_of_pointer(const void* data);

}  // namespace detail
}  // namespace lsfm
