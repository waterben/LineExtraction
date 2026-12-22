//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file laplace_kernel.hpp
/// @brief The CUDA side of a Laplacian filter, behind an interface that names no CUDA type.

#pragma once

#include "device_image.hpp"

namespace lsfm {
namespace detail {

/// @brief The most rows and columns a Laplacian has on the device. OpenCV correlates with a DFT, which rounds, from
/// 130 weights on.
inline constexpr int kMaxLaplaceSize = 11;

/// @brief The weights of a Laplacian, small enough to be passed with the launch of a kernel.
struct LaplaceWeights {
  int size = 0;                                        ///< @brief The rows and columns, odd
  int values[kMaxLaplaceSize * kMaxLaplaceSize] = {};  ///< @brief The weights, row by row without a gap
};

/// @brief Correlate an image with a Laplacian on the current device and its default stream.
///
/// The border reflects once without repeating the outermost pixel, and a response saturates to `short`, as
/// `cv::filter2D` does it with `BORDER_REFLECT_101`.
/// @param image The image; it has more rows and columns than the weights reach beyond a pixel.
/// @param rows Its rows.
/// @param cols Its columns.
/// @param weights The weights; their sum over an image does not overflow an `int`.
/// @param response Receives the response.
/// @throws std::runtime_error When a CUDA call fails.
void laplace_on_device(DeviceImage<const unsigned char> image,
                       int rows,
                       int cols,
                       const LaplaceWeights& weights,
                       DeviceImage<short> response);

}  // namespace detail
}  // namespace lsfm
