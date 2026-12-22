//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lbd_kernel.hpp
/// @brief The CUDA side of the switched LBD descriptor, behind an interface that names no CUDA type.

#pragma once

#include <cstddef>
#include <memory_resource>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief One gradient component in host memory.
/// @tparam T The element type, `short` or `float`.
template <class T>
struct HostImage {
  const T* data = nullptr;  ///< @brief The first pixel
  std::size_t step = 0;     ///< @brief The distance between two rows in bytes
};

/// @brief The gradient of an image in host memory.
/// @tparam T The element type, `short` or `float`.
template <class T>
struct HostGradient {
  HostImage<T> dx{};  ///< @brief The component in x
  HostImage<T> dy{};  ///< @brief The component in y
  int rows = 0;       ///< @brief The rows of both, at least 1
  int cols = 0;       ///< @brief The columns of both, at least 1
};

/// @brief The support region of one line.
struct LbdRegion {
  float x = 0.0F;         ///< @brief The x coordinate of the first sample of the first row
  float y = 0.0F;         ///< @brief Its y coordinate
  float normal_x = 0.0F;  ///< @brief The x component of the line's normal
  float normal_y = 0.0F;  ///< @brief Its y component
  int length = 0;         ///< @brief The number of samples of a row, 0 or more
};

/// @brief The weights of the rows, as `LbdBands` of `lib_lfd` computes them.
struct LbdWeights {
  int bands = 0;                 ///< @brief The number of bands
  int band_width = 0;            ///< @brief The number of rows of a band
  const float* local = nullptr;  ///< @brief `3 * band_width` weights of the rows a band sums
  const float* rows = nullptr;   ///< @brief `bands * band_width` weights of the rows of a region
};

/// @brief Upload a gradient, sum it over the bands of each region on a device and download the sums.
///
/// Every sum is the one `FdcLBD<float>` computes, operation by operation.
///
/// @tparam T The element type, `short` or `float`.
/// @param gradient The gradient.
/// @param regions The regions, at least one.
/// @param weights The weights.
/// @param memory Device memory of `device`, for the gradient, the regions and the sums.
/// @param device The CUDA device index; the current device is left as it was.
/// @param[out] sums Room for `8 * bands` values per region, each region's as `LbdBands::descriptor` reads them.
/// @throws std::out_of_range When `device` names no CUDA device.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
template <class T>
void lbd_band_sums_on_device(const HostGradient<T>& gradient,
                             const std::vector<LbdRegion>& regions,
                             const LbdWeights& weights,
                             std::pmr::memory_resource& memory,
                             int device,
                             float* sums);

}  // namespace detail
}  // namespace lsfm
