//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "current_device.cuh"
#include "device_image.cuh"
#include "nms_kernel.hpp"

#include <cuda_runtime.h>

namespace lsfm {
namespace detail {
namespace {

// The threads of a block cover a tile of this many columns and rows.
constexpr int kTileCols = 32;
constexpr int kTileRows = 8;

// The factors of lib_edge's FastNMS8 and FastNMS4: tan(22.5 degrees) in 15-bit fixed point, and the 2 that makes it
// tan(67.5 degrees).
constexpr unsigned kOne = 1U << 15U;
constexpr unsigned kTan22 = 13573U;
constexpr unsigned kTwo = 1U << 16U;

/// @brief Whether the derivatives filter cut a component off at a limit of `short`.
__device__ bool is_saturated(int xs, int ys) { return xs == 32767 || xs == -32768 || ys == 32767 || ys == -32768; }

/// @brief The direction of a pixel that is a maximum across its edge, else -1.
/// @param m The pixel's magnitude.
/// @param xs Its x derivative.
/// @param ys Its y derivative.
__device__ signed char direction_of_maximum(
    const DeviceImage<const int>& mag, int row, int col, int m, int xs, int ys, bool eight_directions) {
  // A derivative of -32768 takes tan(67.5 degrees) beyond `int`, but not beyond 32 bits.
  const unsigned axs = static_cast<unsigned>(abs(xs));
  const unsigned ays = static_cast<unsigned>(abs(ys)) * kOne;
  const unsigned tan22 = axs * kTan22;
  if (ays < tan22) {
    if (m <= at(mag, row, col - 1) || m < at(mag, row, col + 1)) return -1;
    return eight_directions && xs < 0 ? 6 : 2;
  }
  if (ays > tan22 + axs * kTwo) {
    if (m <= at(mag, row - 1, col) || m < at(mag, row + 1, col)) return -1;
    return eight_directions && ys >= 0 ? 4 : 0;
  }
  const int s = (xs ^ ys) < 0 ? -1 : 1;
  const int behind = at(mag, row + 1, col + s);
  if (m <= at(mag, row - 1, col - s) || m < behind) return -1;
  // Of saturated pixels in a row, which share the largest magnitude, the first counts.
  if (m == behind && !is_saturated(xs, ys)) return -1;
  if (s > 0) return eight_directions && xs < 0 ? 7 : 3;
  return eight_directions && xs < 0 ? 5 : 1;
}

__global__ void suppress(DeviceImage<const short> gx,
                         DeviceImage<const short> gy,
                         int rows,
                         int cols,
                         Suppression suppression,
                         DeviceImage<const int> mag,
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
                        DeviceImage<const int> magnitude,
                        DeviceImage<signed char> direction_map,
                        DeviceImage<unsigned char> seeds,
                        StreamHandle stream) {
  // An error an earlier, unrelated call left behind is not this one's.
  static_cast<void>(cudaGetLastError());
  const dim3 tile(kTileCols, kTileRows);
  const dim3 grid = grid_over(rows, cols, kTileRows, kTileCols);
  suppress<<<grid, tile, 0, stream>>>(gx, gy, rows, cols, suppression, magnitude, direction_map, seeds);
  check(cudaGetLastError(), "edge source", "launch the suppression kernel");
}

}  // namespace detail
}  // namespace lsfm
