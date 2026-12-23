//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "current_device.cuh"
#include "device_image.cuh"
#include "magnitude_kernel.hpp"

#include <cstddef>
#include <cuda_runtime.h>

namespace lsfm {
namespace detail {
namespace {

// A block reduces a square tile of this side before it touches device memory, so equal pixels, such as a flat
// background, cost one atomic per tile rather than one each.
constexpr int kTileSide = 64;
constexpr int kThreads = 256;

constexpr const char* kStage = "edge source";

__global__ void square(
    DeviceImage<const short> gx, DeviceImage<const short> gy, int rows, int cols, DeviceImage<int> mag) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols) return;
  const int xs = at(gx, row, col);
  const int ys = at(gy, row, col);
  // Two derivatives of -32768 give 2^31, the only sum beyond `int`; QuadraticMagnitude takes one off it.
  const unsigned sum = static_cast<unsigned>(xs * xs) + static_cast<unsigned>(ys * ys);
  at(mag, row, col) = static_cast<int>(sum - (sum >> 31U));
}

/// @brief The counts of one block; their number is set by the launch.
extern __shared__ int block_bins[];

template <class FT>
__global__ void count(DeviceImage<const int> magnitude, int rows, int cols, FT scale, int bin_count, int* bins) {
  const int thread = static_cast<int>(threadIdx.x);
  for (int bin = thread; bin < bin_count; bin += kThreads) block_bins[bin] = 0;
  __syncthreads();

  const int first_row = static_cast<int>(blockIdx.y) * kTileSide;
  const int first_col = static_cast<int>(blockIdx.x) * kTileSide;
  for (int i = thread; i < kTileSide * kTileSide; i += kThreads) {
    const int row = first_row + i / kTileSide;
    const int col = first_col + i % kTileSide;
    if (row >= rows || col >= cols) continue;
    const FT bin = static_cast<FT>(at(magnitude, row, col)) * scale;
    if (bin < static_cast<FT>(bin_count)) atomicAdd(&block_bins[static_cast<int>(bin)], 1);
  }
  __syncthreads();

  for (int bin = thread; bin < bin_count; bin += kThreads) {
    if (block_bins[bin] != 0) atomicAdd(&bins[bin], block_bins[bin]);
  }
}

__global__ void find_max(DeviceImage<const int> magnitude, int rows, int cols, int border, int* max) {
  const int first_row = static_cast<int>(blockIdx.y) * kTileSide;
  const int first_col = static_cast<int>(blockIdx.x) * kTileSide;
  int largest = 0;
  for (int i = static_cast<int>(threadIdx.x); i < kTileSide * kTileSide; i += kThreads) {
    const int row = first_row + i / kTileSide;
    const int col = first_col + i % kTileSide;
    if (row < border || row >= rows - border || col < border || col >= cols - border) continue;
    const int m = at(magnitude, row, col);
    if (m > largest) largest = m;
  }
  if (largest > 0) atomicMax(max, largest);
}

}  // namespace

void square_magnitude(
    DeviceImage<const short> gx, DeviceImage<const short> gy, int rows, int cols, DeviceImage<int> magnitude) {
  static_cast<void>(cudaGetLastError());
  const dim3 tile(32, 8);
  square<<<grid_over(rows, cols, 8, 32), tile>>>(gx, gy, rows, cols, magnitude);
  check(cudaGetLastError(), kStage, "launch the magnitude kernel");
}

template <class FT>
void count_magnitudes(DeviceImage<const int> magnitude, int rows, int cols, FT scale, int bin_count, int* bins) {
  // An error an earlier, unrelated call left behind is not this one's.
  static_cast<void>(cudaGetLastError());
  const std::size_t shared = static_cast<std::size_t>(bin_count) * sizeof(int);
  count<FT><<<grid_over(rows, cols, kTileSide, kTileSide), kThreads, shared>>>(magnitude, rows, cols, scale, bin_count,
                                                                               bins);
  check(cudaGetLastError(), kStage, "launch the histogram kernel");
}

template void count_magnitudes<float>(DeviceImage<const int>, int, int, float, int, int*);
template void count_magnitudes<double>(DeviceImage<const int>, int, int, double, int, int*);

void find_magnitude_max(DeviceImage<const int> magnitude, int rows, int cols, int border, int* max) {
  static_cast<void>(cudaGetLastError());
  find_max<<<grid_over(rows, cols, kTileSide, kTileSide), kThreads>>>(magnitude, rows, cols, border, max);
  check(cudaGetLastError(), kStage, "launch the maximum kernel");
}

}  // namespace detail
}  // namespace lsfm
