//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file match_kernel.cu
/// @brief The stages of the switched line matchers on the device: a list of the kept pairs, and the nearest candidate
/// of every line among them.

#include "current_device.cuh"
#include "device_block.cuh"
#include "kernel_support.cuh"
#include "match_kernel.hpp"
#include "pair_tiles.cuh"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cuda_runtime.h>
#include <memory_resource>
#include <optional>
#include <vector>

namespace lsfm {
namespace detail {

namespace {

constexpr const char* kStage = "line matcher";

/// @brief The most pairs one launch tests, a fraction of a second on a slow card.
constexpr std::size_t kMaxTestedPairs = std::size_t{1} << 28;

/// @brief One pair in this many is expected to be kept; the list grows where more are.
constexpr std::size_t kExpectedShare = 16;

/// @brief The most pairs the list has room for before its length is known, 64 MB.
constexpr std::size_t kMaxExpectedPairs = std::size_t{1} << 23;

/// @brief A pair of lines by their indices.
struct IndexPair {
  int first = 0;
  int second = 0;
};

/// @brief Append the kept pairs to a list, in no given order, and count them.
/// @param begin The first line of the launch.
/// @param found The pairs found so far. It goes on counting where the list is full.
template <class Line, class Limits>
__global__ void list_pairs(const Line* first,
                           std::size_t begin,
                           std::size_t first_count,
                           const Line* second,
                           int second_count,
                           int words,
                           Limits limits,
                           unsigned long long capacity,
                           IndexPair* pairs,
                           unsigned long long* found) {
  const TilePart part = tile_part(words);
  const std::size_t index = begin + part.line;
  if (index >= first_count) return;
  const Line line = first[index];
  std::uint64_t bits = kept_bits(line, second, second_count, part.word, limits);
  if (bits == 0) return;
  unsigned long long slot = atomicAdd(found, static_cast<unsigned long long>(__popcll(bits)));
  for (; bits != 0 && slot < capacity; bits &= bits - 1, ++slot) {
    pairs[slot] = {static_cast<int>(index), part.word * kPairWordBits + __ffsll(bits) - 1};
  }
}

/// @brief Compare the descriptors of a pair per thread, and hand the pair to both of its lines as a candidate.
__global__ void rank_pairs(const IndexPair* pairs,
                           std::size_t count,
                           const float* first_descriptors,
                           const float* second_descriptors,
                           CandidateKey* of_first,
                           CandidateKey* of_second) {
  const std::size_t index = thread_index();
  if (index >= count) return;
  const IndexPair pair = pairs[index];
  const float distance = lr_distance(first_descriptors + static_cast<std::size_t>(pair.first) * kLrDescriptorValues,
                                     second_descriptors + static_cast<std::size_t>(pair.second) * kLrDescriptorValues);
  if (!is_ranked(distance)) return;
  atomicMin(of_first + pair.first, candidate_key(distance, pair.second));
  atomicMin(of_second + pair.second, candidate_key(distance, pair.first));
}

/// @brief The kept pairs in device memory.
struct PairList {
  std::optional<DeviceBlock> block{};
  std::size_t count = 0;
};

/// @brief List the kept pairs. A list that turns out too short is written again with the length it needs.
template <class Line, class Limits>
void find_pairs(const DeviceBlock& first,
                std::size_t first_count,
                const DeviceBlock& second,
                std::size_t second_count,
                const Limits& limits,
                std::pmr::memory_resource& memory,
                PairList& list) {
  const std::size_t words = words_per_line(second_count);
  const std::size_t expected = first_count * second_count / kExpectedShare;
  std::size_t capacity = std::clamp<std::size_t>(expected, kPairWordBits, kMaxExpectedPairs);
  const DeviceBlock found(memory, sizeof(unsigned long long));
  for (;;) {
    list.block.emplace(memory, capacity * sizeof(IndexPair));
    check(cudaMemset(found.as<void>(), 0, sizeof(unsigned long long)), kStage, "clear the number of the pairs");
    for_each_tile_launch(first_count, words, kMaxTestedPairs, [&](std::size_t begin, std::size_t, dim3 blocks) {
      list_pairs<<<blocks, kThreadsPerBlock>>>(
          first.template as<Line>(), begin, first_count, second.template as<Line>(), static_cast<int>(second_count),
          static_cast<int>(words), limits, static_cast<unsigned long long>(capacity),
          list.block->template as<IndexPair>(), found.as<unsigned long long>());
      check(cudaGetLastError(), kStage, "launch the test of the pairs");
    });
    unsigned long long count = 0;
    check(cudaMemcpy(&count, found.as<void>(), sizeof(count), cudaMemcpyDeviceToHost), kStage,
          "download the number of the pairs");
    list.count = static_cast<std::size_t>(count);
    if (list.count <= capacity) return;
    capacity = list.count;
    list.block.reset();
  }
}

}  // namespace

template <class Line, class Limits>
NearestCandidates nearest_on_device(const std::vector<Line>& first,
                                    const std::vector<Line>& second,
                                    const Limits& limits,
                                    const DescriptorWriter& write_first,
                                    const DescriptorWriter& write_second,
                                    std::pmr::memory_resource& memory,
                                    int device) {
  require_device(device, kStage);
  const CurrentDevice current(device);
  start_on(current, kStage);

  NearestCandidates nearest;
  PairList pairs;
  {
    const DeviceBlock first_lines(memory, first.size() * sizeof(Line));
    const DeviceBlock second_lines(memory, second.size() * sizeof(Line));
    upload(first.data(), first.size() * sizeof(Line), first_lines.as<void>(), kStage);
    upload(second.data(), second.size() * sizeof(Line), second_lines.as<void>(), kStage);
    find_pairs<Line>(first_lines, first.size(), second_lines, second.size(), limits, memory, pairs);
  }
  nearest.of_first.assign(first.size(), kNoCandidate);
  nearest.of_second.assign(second.size(), kNoCandidate);
  if (pairs.count == 0) return nearest;

  constexpr std::size_t kDescriptorBytes = kLrDescriptorValues * sizeof(float);
  const DeviceBlock first_descriptors(memory, first.size() * kDescriptorBytes);
  const DeviceBlock second_descriptors(memory, second.size() * kDescriptorBytes);
  write_first(memory, first_descriptors.as<float>());
  write_second(memory, second_descriptors.as<float>());

  const std::size_t first_bytes = first.size() * sizeof(CandidateKey);
  const std::size_t second_bytes = second.size() * sizeof(CandidateKey);
  const DeviceBlock of_first(memory, first_bytes);
  const DeviceBlock of_second(memory, second_bytes);
  // Bytes of 0xff are kNoCandidate.
  check(cudaMemset(of_first.as<void>(), 0xff, first_bytes), kStage, "clear the candidates");
  check(cudaMemset(of_second.as<void>(), 0xff, second_bytes), kStage, "clear the candidates");

  constexpr std::size_t kPairsPerLaunch = static_cast<std::size_t>(kMaxSamples) / kLrDescriptorValues;
  for (std::size_t begin = 0; begin < pairs.count; begin += kPairsPerLaunch) {
    const std::size_t count = std::min(kPairsPerLaunch, pairs.count - begin);
    rank_pairs<<<blocks_for(count), kThreadsPerBlock>>>(pairs.block->as<IndexPair>() + begin, count,
                                                        first_descriptors.as<float>(), second_descriptors.as<float>(),
                                                        of_first.as<CandidateKey>(), of_second.as<CandidateKey>());
    check(cudaGetLastError(), kStage, "launch the comparison of the descriptors");
  }
  check(cudaMemcpy(nearest.of_first.data(), of_first.as<void>(), first_bytes, cudaMemcpyDeviceToHost), kStage,
        "download the candidates");
  check(cudaMemcpy(nearest.of_second.data(), of_second.as<void>(), second_bytes, cudaMemcpyDeviceToHost), kStage,
        "download the candidates");
  return nearest;
}

void upload_descriptors(const float* source, std::size_t count, float* target) {
  check(cudaMemcpy(target, source, count * sizeof(float), cudaMemcpyHostToDevice), kStage, "upload the descriptors");
}

template NearestCandidates nearest_on_device<StereoLine, StereoLimits>(const std::vector<StereoLine>&,
                                                                       const std::vector<StereoLine>&,
                                                                       const StereoLimits&,
                                                                       const DescriptorWriter&,
                                                                       const DescriptorWriter&,
                                                                       std::pmr::memory_resource&,
                                                                       int);
template NearestCandidates nearest_on_device<MotionLine, MotionLimits>(const std::vector<MotionLine>&,
                                                                       const std::vector<MotionLine>&,
                                                                       const MotionLimits&,
                                                                       const DescriptorWriter&,
                                                                       const DescriptorWriter&,
                                                                       std::pmr::memory_resource&,
                                                                       int);

}  // namespace detail
}  // namespace lsfm
