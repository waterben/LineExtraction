//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file host_image.hpp
/// @brief An image in host memory as the CUDA kernels take it, without an OpenCV type.

#pragma once

#include <cstddef>

namespace lsfm {
namespace detail {

/// @brief One image, or one gradient component, in host memory.
/// @tparam T The element type.
template <class T>
struct HostImage {
  const T* data = nullptr;  ///< @brief The first pixel
  std::size_t step = 0;     ///< @brief The distance between two rows in bytes
};

}  // namespace detail
}  // namespace lsfm
