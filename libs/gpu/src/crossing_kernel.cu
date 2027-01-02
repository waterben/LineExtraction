//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "crossing_kernel.hpp"
#include "current_device.cuh"
#include "device_image.cuh"

#include <cuda_runtime.h>
#include <stdexcept>

namespace lsfm {
namespace detail {
namespace {

// The threads of a block cover a tile of this many columns and rows.
constexpr int kTileCols = 32;
constexpr int kTileRows = 8;

constexpr const char* kStage = "edge source";

// A candidate: the direction in the lowest three bits, then which neighbor the crossing is with, which pixel is
// marked and whether it is a seed. 0 is no crossing.
constexpr int kDirectionBits = 7;
constexpr int kWithRight = 8;
constexpr int kWithLower = 16;
constexpr int kMarkNeighbor = 32;
constexpr int kIsSeed = 64;

// The states of a candidate.
constexpr unsigned char kWaiting = 0;
constexpr unsigned char kCounts = 1;
constexpr unsigned char kDropped = 2;

// The visits: the seed is the pixel itself, its right or its lower neighbor.
constexpr unsigned char kSeedHere = 1;
constexpr unsigned char kSeedRight = 2;
constexpr unsigned char kSeedBelow = 3;

// How often a thread looks for a decision before it leaves the pixel to the next round.
constexpr int kLooks = 32;

__device__ bool opposite_signs(int a, int b) { return (a ^ b) < 0; }

/// @brief The step of a crossing between a pixel and the next one of its row or column, as `zc_difference`.
///
/// Where one of the two is zero, the values on both sides of that zero have to differ in sign.
/// @param before The response in front of the pixel.
/// @param here The pixel's response.
/// @param next The next pixel's response.
/// @param behind The response behind the next pixel.
/// @return The pixel's response less the next one's, or 0 without a crossing.
__device__ int step_of_crossing(int before, int here, int next, int behind) {
  const int first = here == 0 ? before : here;
  const int last = here != 0 && next == 0 ? behind : next;
  const bool crossing = opposite_signs(here, next) && first != 0 && last != 0 && opposite_signs(first, last);
  return crossing ? here - next : 0;
}

/// @brief The direction of a crossing from the change of the response, as `EZCMap8::mapDiff` and `EZCMap4::mapDiff`.
template <class FT>
__device__ int direction_of_change(int xs, int ys, bool eight_directions) {
  if (xs == 0) return eight_directions && ys > 0 ? 4 : 0;
  if (ys == 0) return eight_directions && xs <= 0 ? 6 : 2;
  const FT quotient = static_cast<FT>(ys) / static_cast<FT>(xs);
  const double d = quotient < 0 ? -quotient : quotient;
  if (d < 0.414) return eight_directions && xs <= 0 ? 6 : 2;
  if (d > 2.414) return eight_directions && ys > 0 ? 4 : 0;
  if (!eight_directions) return (xs > 0) == (ys > 0) ? 3 : 1;
  if (xs > 0) return ys > 0 ? 3 : 1;
  return ys > 0 ? 5 : 7;
}

/// @brief The direction of a normalized gradient, as `EZCMap8::map` and `EZCMap4::map`.
template <class FT>
__device__ int direction_of_gradient(FT xs, FT ys, bool eight_directions) {
  const FT cos22 = static_cast<FT>(0.923879533);
  if (xs > cos22 || -xs > cos22) return eight_directions && xs <= 0 ? 6 : 2;
  if (ys > cos22 || -ys > cos22) return eight_directions && ys > 0 ? 4 : 0;
  if (!eight_directions) return (xs > 0) == (ys > 0) ? 3 : 1;
  if (xs > 0) return ys > 0 ? 3 : 1;
  return ys > 0 ? 5 : 7;
}

/// @brief Find the crossing of every pixel as if no other took it.
template <class FT>
__global__ void find_candidates(DeviceImage<const short> response,
                                int rows,
                                int cols,
                                CrossingSearch search,
                                DeviceImage<unsigned char> candidates,
                                DeviceImage<unsigned char> states) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols) return;
  at(states, row, col) = kWaiting;

  int candidate = 0;
  const int start = search.border;
  // The search looks at the pixel after next.
  const int end = max(search.border, 2);
  if (row >= start && row < rows - end && col >= start && col < cols - end) {
    const int here = at(response, row, col);
    const int right = at(response, row, col + 1);
    const int lower = at(response, row + 1, col);
    const int change_x = step_of_crossing(at(response, row, col - 1), here, right, at(response, row, col + 2));
    const int change_y = step_of_crossing(at(response, row - 1, col), here, lower, at(response, row + 2, col));
    const int size_x = abs(change_x);
    const int size_y = abs(change_y);
    const bool with_lower = size_y > size_x;
    const int size = with_lower ? size_y : size_x;
    if (size > search.low) {
      candidate = direction_of_change<FT>(change_x, change_y, search.directions == 8);
      candidate |= with_lower ? kWithLower : kWithRight;
      const int neighbor = with_lower ? lower : right;
      if (search.nearest && abs(here) > abs(neighbor)) candidate |= kMarkNeighbor;
      if (size > search.high) candidate |= kIsSeed;
    }
  }
  at(candidates, row, col) = static_cast<unsigned char>(candidate);
}

/// @brief Read a state that another thread may be about to change.
__device__ unsigned char state_now(const DeviceImage<unsigned char>& states, int row, int col) {
  return static_cast<const volatile unsigned char&>(at(states, row, col));
}

/// @brief Decide the candidates whose left and upper neighbors are decided.
///
/// A candidate counts unless the crossing of one of the two counts and takes its pixel. A state changes once, from
/// waiting to its decision, so a thread may use a decision of this round or miss it.
__global__ void settle(
    DeviceImage<const unsigned char> candidates, int rows, int cols, DeviceImage<unsigned char> states, int* waiting) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  // A candidate is never in the first row or column, since the border is not searched.
  if (row >= rows || col >= cols || at(candidates, row, col) == 0 || at(states, row, col) != kWaiting) return;
  const bool upper_takes = (at(candidates, row - 1, col) & kWithLower) != 0;
  const bool left_takes = (at(candidates, row, col - 1) & kWithRight) != 0;
  for (int look = 0; look < kLooks; ++look) {
    const unsigned char upper = upper_takes ? state_now(states, row - 1, col) : kDropped;
    const unsigned char left = left_takes ? state_now(states, row, col - 1) : kDropped;
    if (upper == kCounts || left == kCounts) {
      at(states, row, col) = kDropped;
      return;
    }
    if (upper == kDropped && left == kDropped) {
      at(states, row, col) = kCounts;
      return;
    }
  }
  *waiting = 1;
}

/// @brief Write what the crossings that count leave at a pixel.
__global__ void write_crossings(DeviceImage<const unsigned char> candidates,
                                DeviceImage<const unsigned char> states,
                                int rows,
                                int cols,
                                DeviceImage<signed char> direction_map,
                                DeviceImage<unsigned char> seeds,
                                DeviceImage<unsigned char> visits) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols) return;

  int direction = -1;
  bool seed = false;
  // In the order of the search, so a later crossing overwrites the mark of an earlier one, but not its seed.
  if (row > 0 && at(states, row - 1, col) == kCounts) {
    const int upper = at(candidates, row - 1, col);
    if ((upper & kWithLower) != 0) {
      const bool marked = (upper & kMarkNeighbor) != 0;
      direction = marked ? upper & kDirectionBits : -2;
      seed = marked && (upper & kIsSeed) != 0;
    }
  }
  if (col > 0 && at(states, row, col - 1) == kCounts) {
    const int left = at(candidates, row, col - 1);
    if ((left & kWithRight) != 0) {
      const bool marked = (left & kMarkNeighbor) != 0;
      direction = marked ? left & kDirectionBits : -2;
      seed = seed || (marked && (left & kIsSeed) != 0);
    }
  }
  unsigned char visit = 0;
  if (at(states, row, col) == kCounts) {
    const int candidate = at(candidates, row, col);
    const bool marked = (candidate & kMarkNeighbor) == 0;
    direction = marked ? candidate & kDirectionBits : -2;
    if ((candidate & kIsSeed) != 0) {
      seed = seed || marked;
      visit = marked ? kSeedHere : (candidate & kWithRight) != 0 ? kSeedRight : kSeedBelow;
    }
  }
  at(direction_map, row, col) = static_cast<signed char>(direction);
  at(seeds, row, col) = seed ? 255 : 0;
  at(visits, row, col) = visit;
}

__global__ void move_to_seeds(DeviceImage<const unsigned char> visits, int cols, int* indices, int count) {
  const int i = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  if (i >= count) return;
  const int pixel = indices[i];
  const unsigned char visit = at(visits, pixel / cols, pixel % cols);
  if (visit == kSeedRight) indices[i] = pixel + 1;
  if (visit == kSeedBelow) indices[i] = pixel + cols;
}

template <class FT>
__global__ void find_along_gradient(DeviceImage<const short> gx,
                                    DeviceImage<const short> gy,
                                    DeviceImage<const short> response,
                                    int rows,
                                    int cols,
                                    CrossingSearch search,
                                    DeviceImage<signed char> direction_map,
                                    DeviceImage<unsigned char> seeds) {
  const int col = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  const int row = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);
  if (row >= rows || col >= cols) return;

  int direction = -1;
  bool seed = false;
  const int border = search.border;
  if (row >= border && row < rows - border && col >= border && col < cols - border) {
    const double x = at(gx, row, col);
    const double y = at(gy, row, col);
    if (x != 0 || y != 0) {
      // In `double` for `float` too: that rounds the length correctly, as std::hypot does it on the hosts tested.
      const FT length = static_cast<FT>(sqrt(x * x + y * y));
      const FT xs = static_cast<FT>(x) / length;
      const FT ys = static_cast<FT>(y) / length;
      const int here = at(response, row, col);
      const int there = at(response, row + static_cast<int>(round(ys)), col + static_cast<int>(round(xs)));
      if (opposite_signs(here, there) && here != 0 && there != 0) {
        const int size = abs(here - there);
        if (size > search.low) {
          direction = direction_of_gradient<FT>(xs, ys, search.directions == 8);
          seed = size > search.high;
        }
      }
    }
  }
  at(direction_map, row, col) = static_cast<signed char>(direction);
  at(seeds, row, col) = seed ? 255 : 0;
}

}  // namespace

void cross_neighbors(DeviceImage<const short> response,
                     int rows,
                     int cols,
                     const CrossingSearch& search,
                     const CrossingScratch& scratch,
                     DeviceImage<signed char> direction_map,
                     DeviceImage<unsigned char> seeds,
                     DeviceImage<unsigned char> visits) {
  // An error an earlier, unrelated call left behind is not this one's.
  static_cast<void>(cudaGetLastError());
  const dim3 tile(kTileCols, kTileRows);
  const dim3 grid = grid_over(rows, cols, kTileRows, kTileCols);
  const DeviceImage<const unsigned char> candidates{scratch.candidates.data, scratch.candidates.step};
  if (search.single_precision) {
    find_candidates<float><<<grid, tile>>>(response, rows, cols, search, scratch.candidates, scratch.states);
  } else {
    find_candidates<double><<<grid, tile>>>(response, rows, cols, search, scratch.candidates, scratch.states);
  }
  check(cudaGetLastError(), kStage, "launch the first crossing kernel");

  // Every round decides at least the first waiting pixel of each chain, and a chain steps right or down only.
  int waiting = 1;
  for (int round = 0; waiting != 0; ++round) {
    if (round > rows + cols) throw std::runtime_error("edge source: the zero crossings do not settle");
    check(cudaMemset(scratch.waiting, 0, sizeof(int)), kStage, "clear the crossing flag");
    settle<<<grid, tile>>>(candidates, rows, cols, scratch.states, scratch.waiting);
    check(cudaGetLastError(), kStage, "launch the settling kernel");
    check(cudaMemcpy(&waiting, scratch.waiting, sizeof(int), cudaMemcpyDeviceToHost), kStage, "read the crossing flag");
  }

  write_crossings<<<grid, tile>>>(candidates,
                                  DeviceImage<const unsigned char>{scratch.states.data, scratch.states.step}, rows,
                                  cols, direction_map, seeds, visits);
  check(cudaGetLastError(), kStage, "launch the last crossing kernel");
}

void seeds_of_visits(DeviceImage<const unsigned char> visits, int cols, int* indices, int count) {
  if (count == 0) return;
  static_cast<void>(cudaGetLastError());
  constexpr int kThreads = 256;
  move_to_seeds<<<(count + kThreads - 1) / kThreads, kThreads>>>(visits, cols, indices, count);
  check(cudaGetLastError(), kStage, "launch the seed kernel");
}

void cross_along_gradient(DeviceImage<const short> gx,
                          DeviceImage<const short> gy,
                          DeviceImage<const short> response,
                          int rows,
                          int cols,
                          const CrossingSearch& search,
                          DeviceImage<signed char> direction_map,
                          DeviceImage<unsigned char> seeds) {
  static_cast<void>(cudaGetLastError());
  const dim3 tile(kTileCols, kTileRows);
  const dim3 grid = grid_over(rows, cols, kTileRows, kTileCols);
  if (search.single_precision) {
    find_along_gradient<float><<<grid, tile>>>(gx, gy, response, rows, cols, search, direction_map, seeds);
  } else {
    find_along_gradient<double><<<grid, tile>>>(gx, gy, response, rows, cols, search, direction_map, seeds);
  }
  check(cudaGetLastError(), kStage, "launch the kernel for crossings along the gradient");
}

}  // namespace detail
}  // namespace lsfm
