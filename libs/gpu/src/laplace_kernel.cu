//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "current_device.cuh"
#include "device_image.cuh"
#include "laplace_kernel.hpp"

#include <cuda_runtime.h>

namespace lsfm {
namespace detail {
namespace {

// The threads of a block cover a tile of this many columns and rows.
constexpr int kTileCols = 32;
constexpr int kTileRows = 8;

/// @brief The index inside an image that a border pixel reflects.
__device__ int reflect(int index, int size) {
  if (index < 0) return -index;
  return index < size ? index : 2 * size - 2 - index;
}

__global__ void correlate(
    DeviceImage<const unsigned char> image, int rows, int cols, LaplaceWeights weights, DeviceImage<short> response) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols) return;
  const int reach = weights.size / 2;
  int sum = 0;
  for (int i = 0; i < weights.size; ++i) {
    const int source_row = reflect(row + i - reach, rows);
    for (int j = 0; j < weights.size; ++j) {
      sum += weights.values[i * weights.size + j] * at(image, source_row, reflect(col + j - reach, cols));
    }
  }
  at(response, row, col) = static_cast<short>(min(max(sum, -32768), 32767));
}

}  // namespace

void laplace_on_device(DeviceImage<const unsigned char> image,
                       int rows,
                       int cols,
                       const LaplaceWeights& weights,
                       DeviceImage<short> response) {
  // An error an earlier, unrelated call left behind is not this one's.
  static_cast<void>(cudaGetLastError());
  const dim3 tile(kTileCols, kTileRows);
  correlate<<<grid_over(rows, cols, kTileRows, kTileCols), tile>>>(image, rows, cols, weights, response);
  check(cudaGetLastError(), "edge source", "launch the Laplacian kernel");
}

}  // namespace detail
}  // namespace lsfm
