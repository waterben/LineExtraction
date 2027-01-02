//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_image.cuh
/// @brief What the kernels that read and write pitched images share.

#pragma once

#include "device_image.hpp"

#include <cstddef>
#include <cuda_runtime.h>
#include <type_traits>

namespace lsfm {
namespace detail {

/// @brief A pixel of a pitched image; the byte pointer is const where the pixel type is.
template <class T>
__device__ T& at(const DeviceImage<T>& image, int row, int col) {
  using Byte = std::conditional_t<std::is_const_v<T>, const char, char>;
  auto* const line = reinterpret_cast<Byte*>(image.data) + static_cast<std::size_t>(row) * image.step;
  return reinterpret_cast<T*>(line)[col];
}

/// @brief The blocks that cover an image with tiles of a size.
inline dim3 grid_over(int rows, int cols, int tile_rows, int tile_cols) {
  return dim3((cols + tile_cols - 1) / tile_cols, (rows + tile_rows - 1) / tile_rows);
}

}  // namespace detail
}  // namespace lsfm
