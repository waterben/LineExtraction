//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file nms_kernel.hpp
/// @brief The CUDA side of the non-maximum suppression, behind an interface that names no CUDA type.

#pragma once

#include <cstddef>

namespace lsfm {
namespace detail {

/// @brief What the non-maximum suppression is asked for.
struct Suppression {
  int low = 0;         ///< @brief A pixel is kept where its magnitude is above this
  int high = 0;        ///< @brief A kept pixel is a seed where its magnitude is above this
  int border = 1;      ///< @brief The width of the frame that is never kept, at least 1
  int directions = 8;  ///< @brief How many directions the direction map tells apart: 8 or 4
};

/// @brief An image in device memory whose rows start `step` bytes apart.
/// @tparam T The pixel type, `const` for an image that is only read.
template <class T>
struct DeviceImage {
  T* data = nullptr;     ///< @brief The first pixel
  std::size_t step = 0;  ///< @brief The bytes from one row to the next
};

/// @brief Square the magnitude, suppress what is not a maximum across the edge and mark the seeds, on the current
/// device and its default stream.
///
/// The result is that of `FastNMS8<short, int, FT>` and `FastNMS4<short, int, FT>` on the squared magnitude. All
/// images have the same size, larger than twice the border.
/// @param gx The x derivative; no absolute value above 27145, where the CPU's products overflow.
/// @param gy The y derivative, with the same limit.
/// @param rows The rows of every image.
/// @param cols The columns of every image.
/// @param suppression The thresholds, the border and the directions.
/// @param magnitude Receives `gx * gx + gy * gy`.
/// @param direction_map Receives the direction of a kept pixel and -1 elsewhere.
/// @param seeds Receives 255 for a seed and 0 elsewhere.
/// @throws std::runtime_error When a CUDA call fails.
void suppress_on_device(DeviceImage<const short> gx,
                        DeviceImage<const short> gy,
                        int rows,
                        int cols,
                        const Suppression& suppression,
                        DeviceImage<int> magnitude,
                        DeviceImage<signed char> direction_map,
                        DeviceImage<unsigned char> seeds);

}  // namespace detail
}  // namespace lsfm
