//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "current_device.cuh"
#include "device_image.cuh"
#include "linking_kernel.hpp"

#include <cuda_runtime.h>

namespace lsfm {
namespace detail {
namespace {

// The threads of a block cover a tile of this many columns and rows.
constexpr int kTileCols = 32;
constexpr int kTileRows = 8;

constexpr const char* kStage = "edge source";

// Every edge pixel points to a pixel of its component with a smaller index or, as the component's root, to itself.
constexpr int kNoEdge = -1;      // the label of a pixel that is no edge
constexpr int kLinkedRoot = -2;  // the label of a root whose component has a seed

/// @brief The root of a pixel's component as it is now.
__device__ int find_root(const int* labels, int pixel) {
  int parent = labels[pixel];
  while (parent != pixel) {
    pixel = parent;
    parent = labels[pixel];
  }
  return pixel;
}

/// @brief Join the components of two pixels while other threads join others.
__device__ void unite(int* labels, int a, int b) {
  while (true) {
    a = find_root(labels, a);
    b = find_root(labels, b);
    if (a == b) return;
    if (a < b) {
      const int c = a;
      a = b;
      b = c;
    }
    // Point the root with the larger index to the other. Where another thread was faster, `a` was no root any more:
    // what it pointed to is still to be joined with `b`.
    const int before = atomicMin(&labels[a], b);
    if (before == a) return;
    a = before;
  }
}

__global__ void start_labels(DeviceImage<const signed char> direction_map,
                             DeviceImage<const unsigned char> seeds,
                             int rows,
                             int cols,
                             int smallest_direction,
                             int* labels) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols) return;
  const int pixel = row * cols + col;
  const bool edge = at(direction_map, row, col) >= smallest_direction || at(seeds, row, col) != 0;
  labels[pixel] = edge ? pixel : kNoEdge;
}

__global__ void join_neighbors(int rows, int cols, int* labels) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols) return;
  const int pixel = row * cols + col;
  if (labels[pixel] == kNoEdge) return;
  // The other four neighbors join this pixel from their side.
  if (col > 0 && labels[pixel - 1] != kNoEdge) unite(labels, pixel, pixel - 1);
  if (row == 0) return;
  if (col > 0 && labels[pixel - cols - 1] != kNoEdge) unite(labels, pixel, pixel - cols - 1);
  if (labels[pixel - cols] != kNoEdge) unite(labels, pixel, pixel - cols);
  if (col + 1 < cols && labels[pixel - cols + 1] != kNoEdge) unite(labels, pixel, pixel - cols + 1);
}

__global__ void flatten(int rows, int cols, int* labels) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols) return;
  const int pixel = row * cols + col;
  if (labels[pixel] != kNoEdge) labels[pixel] = find_root(labels, pixel);
}

__global__ void mark_roots(DeviceImage<const unsigned char> seeds, int rows, int cols, int* labels) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols || at(seeds, row, col) == 0) return;
  // A root that is a seed itself may be marked already.
  const int root = labels[row * cols + col];
  if (root != kLinkedRoot) labels[root] = kLinkedRoot;
}

__global__ void write_map(DeviceImage<const signed char> direction_map,
                          int rows,
                          int cols,
                          LinkedMap map,
                          const int* labels,
                          DeviceImage<signed char> linked) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols) return;
  const int label = labels[row * cols + col];
  const bool keep = label == kLinkedRoot || (label != kNoEdge && labels[label] == kLinkedRoot);
  if (map == LinkedMap::kBinary) {
    at(linked, row, col) = keep ? 1 : 0;
  } else {
    at(linked, row, col) = keep ? at(direction_map, row, col) : static_cast<signed char>(-1);
  }
}

}  // namespace

void link_edges(DeviceImage<const signed char> direction_map,
                DeviceImage<const unsigned char> seeds,
                int rows,
                int cols,
                LinkedMap map,
                int* labels,
                DeviceImage<signed char> linked) {
  // An error an earlier, unrelated call left behind is not this one's.
  static_cast<void>(cudaGetLastError());
  const dim3 tile(kTileCols, kTileRows);
  const dim3 grid = grid_over(rows, cols, kTileRows, kTileCols);
  start_labels<<<grid, tile>>>(direction_map, seeds, rows, cols, map == LinkedMap::kBinary ? 1 : 0, labels);
  check(cudaGetLastError(), kStage, "launch the first linking kernel");
  join_neighbors<<<grid, tile>>>(rows, cols, labels);
  check(cudaGetLastError(), kStage, "launch the joining kernel");
  flatten<<<grid, tile>>>(rows, cols, labels);
  check(cudaGetLastError(), kStage, "launch the flattening kernel");
  mark_roots<<<grid, tile>>>(seeds, rows, cols, labels);
  check(cudaGetLastError(), kStage, "launch the marking kernel");
  write_map<<<grid, tile>>>(direction_map, rows, cols, map, labels, linked);
  check(cudaGetLastError(), kStage, "launch the last linking kernel");
}

}  // namespace detail
}  // namespace lsfm
