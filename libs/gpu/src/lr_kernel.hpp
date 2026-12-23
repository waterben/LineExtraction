//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lr_kernel.hpp
/// @brief The CUDA side of the switched left-right descriptor, behind an interface that names no CUDA type.

#pragma once

#include "host_image.hpp"

#include <cstddef>
#include <memory_resource>
#include <vector>

namespace lsfm {
namespace detail {

constexpr int kLrRows = 4;         ///< @brief The rows beside a line: two on its left, then two on its right
constexpr int kLrSumsPerRow = 10;  ///< @brief The sums of a row

/// @brief The gradient and the image in host memory.
/// @tparam G The element type of the gradient, `short` or `float`.
/// @tparam I The element type of the image, `unsigned char` or `float`.
template <class G, class I>
struct LrImages {
  HostImage<G> gx{};   ///< @brief The gradient in x
  HostImage<G> gy{};   ///< @brief The gradient in y
  HostImage<I> img{};  ///< @brief The image
  int rows = 0;        ///< @brief The rows of all three, at least 1
  int cols = 0;        ///< @brief The columns of all three, at least 1
};

/// @brief The positions the descriptor of one line samples.
struct LrRegion {
  float x[kLrRows] = {};  ///< @brief The x coordinate of the first position of each row
  float y[kLrRows] = {};  ///< @brief Its y coordinate
  float along_x = 0.0F;   ///< @brief The way from a position to the next one of its row, in x
  float along_y = 0.0F;   ///< @brief The same in y
  float normal_x = 0.0F;  ///< @brief The x component of the line's normal
  float normal_y = 0.0F;  ///< @brief Its y component
  int steps = 0;          ///< @brief The number of positions of a row, 0 or more
  float norm = 0.0F;      ///< @brief The factor from a sum to its mean, as `GradImgRows::norm` gives it
};

/// @brief Upload the images, sum them along each row of each region on a device and download the sums.
///
/// Every sum is the one `GchGradImgInterpolate<float>` computes, operation by operation.
///
/// @tparam G The element type of the gradient, `short` or `float`.
/// @tparam I The element type of the image, `unsigned char` or `float`.
/// @param images The images.
/// @param regions The regions, at least one.
/// @param memory Device memory of `device`, for the images, the regions and the sums.
/// @param device The CUDA device index; the current device is left as it was.
/// @param[out] sums Room for `kLrRows * kLrSumsPerRow` values per region, each row's as `GradImgRows::values` reads
/// them.
/// @throws std::out_of_range When `device` names no CUDA device.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
template <class G, class I>
void lr_row_sums_on_device(const LrImages<G, I>& images,
                           const std::vector<LrRegion>& regions,
                           std::pmr::memory_resource& memory,
                           int device,
                           float* sums);

/// @brief Upload the images and write the descriptors of the regions to memory of the current device.
///
/// Every value is the one `GchGradImgInterpolate<float>` computes, operation by operation. The kernels may still run
/// when the function returns.
///
/// @tparam G The element type of the gradient, `short` or `float`.
/// @tparam I The element type of the image, `unsigned char` or `float`.
/// @param images The images.
/// @param regions The regions, at least one.
/// @param memory Memory of the current device, for the images, the regions and the sums.
/// @param[out] descriptors Device memory for `kLrRows * kLrSumsPerRow` values per region.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
template <class G, class I>
void lr_descriptors_to_device(const LrImages<G, I>& images,
                              const std::vector<LrRegion>& regions,
                              std::pmr::memory_resource& memory,
                              float* descriptors);

}  // namespace detail
}  // namespace lsfm
