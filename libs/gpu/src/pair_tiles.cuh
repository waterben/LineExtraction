//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file pair_tiles.cuh
/// @brief How the kernels that test every pair of two sets of lines share the pairs among their threads.
///
/// A block tests a tile: `kThreadsPerBlock` lines of the first set, one per thread, against the `kPairWordBits` lines
/// of the second set that share a word. Its threads read the same line of the second set at the same time.

#pragma once

#include "kernel_support.cuh"
#include "pair_kernel.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cuda_runtime.h>

namespace lsfm {
namespace detail {

/// @brief The pairs a thread tests: one line of the first set and one word of the second.
struct TilePart {
  std::size_t line = 0;  ///< @brief The line, counted from the first one of the launch; it may lie behind the last
  int word = 0;          ///< @brief The word
};

/// @brief The pairs of the calling thread.
/// @param words The words per line.
/// @return The line and the word.
__device__ inline TilePart tile_part(int words) {
  return {static_cast<std::size_t>(blockIdx.x / words) * kThreadsPerBlock + threadIdx.x,
          static_cast<int>(blockIdx.x % words)};
}

/// @brief Test a line against the lines of a word.
/// @tparam Line `StereoLine` or `MotionLine`.
/// @tparam Limits `StereoLimits` or `MotionLimits`.
/// @param line The line of the first set.
/// @param second The lines of the second set.
/// @param second_count Their number.
/// @param word The word.
/// @param limits The limits.
/// @return The word, a bit set for each pair that is kept.
template <class Line, class Limits>
__device__ std::uint64_t kept_bits(
    const Line& line, const Line* second, int second_count, int word, const Limits& limits) {
  const int begin = word * kPairWordBits;
  const int count = min(second_count - begin, kPairWordBits);
  std::uint64_t bits = 0;
  for (int i = 0; i < count; ++i) {
    if (is_pair(line, second[begin + i], limits)) bits |= std::uint64_t{1} << i;
  }
  return bits;
}

/// @brief Launch the tiles of all lines of the first set, in parts of a bounded number of pairs.
/// @tparam Launch A function that takes the first line of a part, its number of lines and its blocks.
/// @param first_count The lines of the first set.
/// @param words The words per line.
/// @param max_pairs The most pairs of a part, unless `kThreadsPerBlock` lines alone have more.
/// @param launch The function.
template <class Launch>
void for_each_tile_launch(std::size_t first_count, std::size_t words, std::size_t max_pairs, const Launch& launch) {
  const std::size_t tile_rows = std::max<std::size_t>(max_pairs / (words * kPairWordBits * kThreadsPerBlock), 1);
  const std::size_t lines = tile_rows * kThreadsPerBlock;
  for (std::size_t begin = 0; begin < first_count; begin += lines) {
    const std::size_t count = std::min(lines, first_count - begin);
    launch(begin, count, dim3(blocks_for(count).x * static_cast<unsigned int>(words)));
  }
}

}  // namespace detail
}  // namespace lsfm
