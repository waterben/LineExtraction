//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_image.hpp
/// @brief How the interfaces of the kernels name an image in device memory, without a CUDA type.

#pragma once

#include <cstddef>

namespace lsfm {
namespace detail {

/// @brief An image in device memory whose rows start `step` bytes apart.
/// @tparam T The pixel type, `const` for an image that is only read.
template <class T>
struct DeviceImage {
  T* data = nullptr;     ///< @brief The first pixel
  std::size_t step = 0;  ///< @brief The bytes from one row to the next
};

}  // namespace detail
}  // namespace lsfm
