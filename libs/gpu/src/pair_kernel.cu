//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "current_device.cuh"
#include "device_block.cuh"
#include "kernel_support.cuh"
#include "pair_kernel.hpp"
#include "pair_tiles.cuh"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cuda_runtime.h>
#include <memory_resource>
#include <vector>

namespace lsfm {
namespace detail {

namespace {

constexpr const char* kStage = "line filter";

/// @brief The most pairs of a launch, whose words take 4 MB: the host reads them part by part from one small buffer.
constexpr std::size_t kMaxPairs = std::size_t{1} << 25;

/// @brief Write a word per thread. The words of a line follow one another.
template <class Line, class Limits>
__global__ void test_pairs(const Line* first,
                           std::size_t first_count,
                           const Line* second,
                           int second_count,
                           int words,
                           Limits limits,
                           std::uint64_t* kept) {
  const TilePart part = tile_part(words);
  if (part.line >= first_count) return;
  const Line line = first[part.line];
  kept[part.line * words + part.word] = kept_bits(line, second, second_count, part.word, limits);
}

}  // namespace

template <class Line, class Limits>
void pairs_on_device(const std::vector<Line>& first,
                     const std::vector<Line>& second,
                     const Limits& limits,
                     std::pmr::memory_resource& memory,
                     int device,
                     const KeptWords& read) {
  require_device(device, kStage);
  const CurrentDevice current(device);
  start_on(current, kStage);

  const DeviceBlock first_lines(memory, first.size() * sizeof(Line));
  const DeviceBlock second_lines(memory, second.size() * sizeof(Line));
  upload(first.data(), first.size() * sizeof(Line), first_lines.as<void>(), kStage);
  upload(second.data(), second.size() * sizeof(Line), second_lines.as<void>(), kStage);

  const std::size_t words = words_per_line(second.size());
  std::vector<std::uint64_t> kept;
  for_each_tile_launch(first.size(), words, kMaxPairs, [&](std::size_t begin, std::size_t lines, dim3 blocks) {
    const std::size_t bytes = lines * words * sizeof(std::uint64_t);
    const DeviceBlock kept_words(memory, bytes);
    test_pairs<<<blocks, kThreadsPerBlock>>>(first_lines.template as<Line>() + begin, lines,
                                             second_lines.template as<Line>(), static_cast<int>(second.size()),
                                             static_cast<int>(words), limits, kept_words.as<std::uint64_t>());
    check(cudaGetLastError(), kStage, "launch the test of the pairs");
    kept.resize(std::max(kept.size(), lines * words));
    check(cudaMemcpy(kept.data(), kept_words.as<void>(), bytes, cudaMemcpyDeviceToHost), kStage, "download the pairs");
    read(kept.data(), lines);
  });
}

template void pairs_on_device<StereoLine, StereoLimits>(const std::vector<StereoLine>&,
                                                        const std::vector<StereoLine>&,
                                                        const StereoLimits&,
                                                        std::pmr::memory_resource&,
                                                        int,
                                                        const KeptWords&);
template void pairs_on_device<MotionLine, MotionLimits>(const std::vector<MotionLine>&,
                                                        const std::vector<MotionLine>&,
                                                        const MotionLimits&,
                                                        std::pmr::memory_resource&,
                                                        int,
                                                        const KeptWords&);

}  // namespace detail
}  // namespace lsfm
