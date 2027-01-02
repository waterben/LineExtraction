//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file crossing_kernel.hpp
/// @brief The CUDA side of the zero crossings of a Laplacian, behind an interface that names no CUDA type.

#pragma once

#include "device_image.hpp"

namespace lsfm {
namespace detail {

/// @brief What a search for zero crossings is asked for.
struct CrossingSearch {
  int low = 0;                   ///< @brief A crossing is kept where the response changes by more than this
  int high = 0;                  ///< @brief A kept crossing is a seed where it changes by more than this
  int border = 2;                ///< @brief The width of the frame that is not searched, at least 1
  int directions = 8;            ///< @brief How many directions the direction map tells apart: 8 or 4
  bool nearest = true;           ///< @brief Of the two pixels, mark the one nearer to zero (`NCC_BASIC`)
  bool single_precision = true;  ///< @brief Compute quotients in `float`, else in `double`
};

/// @brief Images the search for crossings between neighbors works in, of the size of the response.
struct CrossingScratch {
  DeviceImage<unsigned char> candidates{};  ///< @brief The crossing of each pixel, whether it counts or not
  DeviceImage<unsigned char> states{};      ///< @brief Whether it counts
  int* waiting = nullptr;                   ///< @brief One value
};

/// @brief Find the zero crossings between a pixel and its right or lower neighbor, on the current device.
///
/// The result is that of `zc_base` with `short` responses. That function takes the pixels in reading order; a crossing
/// takes both its pixels, and a pixel that is taken is not searched itself.
/// @param response The Laplacian.
/// @param rows The rows of every image.
/// @param cols The columns of every image.
/// @param search The thresholds, the border and how to mark a crossing. Below and to the right at least 2 pixels are
/// not searched.
/// @param scratch The images to work in.
/// @param direction_map Receives the direction of a marked pixel, -2 for a crossing's other pixel and -1 elsewhere.
/// @param seeds Receives 255 for a seed and 0 elsewhere.
/// @param visits Receives, at the pixel a seed was found from, which pixel is the seed, and 0 elsewhere; it is the
/// input of `seeds_of_visits`.
/// @throws std::runtime_error When a CUDA call fails.
void cross_neighbors(DeviceImage<const short> response,
                     int rows,
                     int cols,
                     const CrossingSearch& search,
                     const CrossingScratch& scratch,
                     DeviceImage<signed char> direction_map,
                     DeviceImage<unsigned char> seeds,
                     DeviceImage<unsigned char> visits);

/// @brief Turn the linear indices of nonzero visits into those of the seeds found there, on the current device.
/// @param visits The visits.
/// @param cols The columns of the image.
/// @param indices The indices, in device memory.
/// @param count Their number.
/// @throws std::runtime_error When a CUDA call fails.
void seeds_of_visits(DeviceImage<const unsigned char> visits, int cols, int* indices, int count);

/// @brief Find the zero crossings between a pixel and its neighbor along the gradient, on the current device and its
/// default stream.
///
/// The result is that of `FastZC::process` with `short` derivatives and responses.
/// @param gx The x derivative.
/// @param gy The y derivative.
/// @param response The Laplacian.
/// @param rows The rows of every image.
/// @param cols The columns of every image.
/// @param search The thresholds and the border.
/// @param direction_map Receives the direction of a crossing and -1 elsewhere.
/// @param seeds Receives 255 for a seed and 0 elsewhere.
/// @throws std::runtime_error When a CUDA call fails.
void cross_along_gradient(DeviceImage<const short> gx,
                          DeviceImage<const short> gy,
                          DeviceImage<const short> response,
                          int rows,
                          int cols,
                          const CrossingSearch& search,
                          DeviceImage<signed char> direction_map,
                          DeviceImage<unsigned char> seeds);

}  // namespace detail
}  // namespace lsfm
