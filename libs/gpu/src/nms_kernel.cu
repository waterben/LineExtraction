//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "current_device.cuh"
#include "nms_kernel.hpp"

#include <cstddef>
#include <cuda_runtime.h>
#include <type_traits>

namespace lsfm {
namespace detail {
namespace {

// The threads of a block cover a tile of this many columns and rows.
constexpr int kTileCols = 32;
constexpr int kTileRows = 8;

// The factors of lib_edge's FastNMS8 and FastNMS4: tan(22.5 degrees) in 15-bit fixed point, and the 2 that makes it
// tan(67.5 degrees).
constexpr int kOne = 1 << 15;
constexpr int kTan22 = 13573;
constexpr int kTwo = 1 << 16;

/// @brief A pixel of a pitched image; the byte pointer is const where the pixel type is.
template <class T>
__device__ T& at(const DeviceImage<T>& image, int row, int col) {
  using Byte = std::conditional_t<std::is_const_v<T>, const char, char>;
  auto* const line = reinterpret_cast<Byte*>(image.data) + static_cast<std::size_t>(row) * image.step;
  return reinterpret_cast<T*>(line)[col];
}

/// @brief The direction of a pixel that is a maximum across its edge, else -1.
/// @param m The pixel's magnitude.
/// @param xs Its x derivative.
/// @param ys Its y derivative.
__device__ signed char direction_of_maximum(
    const DeviceImage<int>& mag, int row, int col, int m, int xs, int ys, bool eight_directions) {
  const int axs = abs(xs);
  const int ays = abs(ys) * kOne;
  const int tan22 = axs * kTan22;
  if (ays < tan22) {
    if (m <= at(mag, row, col - 1) || m < at(mag, row, col + 1)) return -1;
    return eight_directions && xs < 0 ? 6 : 2;
  }
  if (ays > tan22 + axs * kTwo) {
    if (m <= at(mag, row - 1, col) || m < at(mag, row + 1, col)) return -1;
    return eight_directions && ys >= 0 ? 4 : 0;
  }
  const int s = (xs ^ ys) < 0 ? -1 : 1;
  if (m <= at(mag, row - 1, col - s) || m <= at(mag, row + 1, col + s)) return -1;
  if (s > 0) return eight_directions && xs < 0 ? 7 : 3;
  return eight_directions && xs < 0 ? 5 : 1;
}

__global__ void square_magnitude(
    DeviceImage<const short> gx, DeviceImage<const short> gy, int rows, int cols, DeviceImage<int> mag) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols) return;
  const int xs = at(gx, row, col);
  const int ys = at(gy, row, col);
  at(mag, row, col) = xs * xs + ys * ys;
}

__global__ void suppress(DeviceImage<const short> gx,
                         DeviceImage<const short> gy,
                         int rows,
                         int cols,
                         Suppression suppression,
                         DeviceImage<int> mag,
                         DeviceImage<signed char> direction_map,
                         DeviceImage<unsigned char> seeds) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols) return;

  signed char direction = -1;
  bool seed = false;
  const int border = suppression.border;
  if (row >= border && row < rows - border && col >= border && col < cols - border) {
    const int m = at(mag, row, col);
    if (m > suppression.low) {
      direction =
          direction_of_maximum(mag, row, col, m, at(gx, row, col), at(gy, row, col), suppression.directions == 8);
      seed = direction >= 0 && m > suppression.high;
    }
  }
  at(direction_map, row, col) = direction;
  at(seeds, row, col) = seed ? 255 : 0;
}

}  // namespace

void suppress_on_device(DeviceImage<const short> gx,
                        DeviceImage<const short> gy,
                        int rows,
                        int cols,
                        const Suppression& suppression,
                        DeviceImage<int> magnitude,
                        DeviceImage<signed char> direction_map,
                        DeviceImage<unsigned char> seeds) {
  // An error an earlier, unrelated call left behind is not this one's.
  static_cast<void>(cudaGetLastError());
  const dim3 tile(kTileCols, kTileRows);
  const dim3 grid((cols + kTileCols - 1) / kTileCols, (rows + kTileRows - 1) / kTileRows);
  square_magnitude<<<grid, tile>>>(gx, gy, rows, cols, magnitude);
  check(cudaGetLastError(), "edge source", "launch the magnitude kernel");
  suppress<<<grid, tile>>>(gx, gy, rows, cols, suppression, magnitude, direction_map, seeds);
  check(cudaGetLastError(), "edge source", "launch the suppression kernel");
}

}  // namespace detail
}  // namespace lsfm
