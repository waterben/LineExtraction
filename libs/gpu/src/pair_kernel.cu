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

#include <cstddef>
#include <cstdint>
#include <cuda_runtime.h>
#include <memory_resource>
#include <vector>

namespace lsfm {
namespace detail {

namespace {

constexpr const char* kStage = "line filter";

/// @brief Count, per line of the first set, the lines of the second it is kept with.
template <class Line, class Limits>
__global__ void count_pairs(
    const Line* first, std::size_t count, const Line* second, int second_count, Limits limits, int* counts) {
  const std::size_t index = thread_index();
  if (index >= count) return;
  const Line line = first[index];
  int kept = 0;
  for (int other = 0; other < second_count; ++other) kept += is_pair(line, second[other], limits) ? 1 : 0;
  counts[index] = kept;
}

/// @brief Write, per line of the first set, the lines of the second it is kept with, from its offset on.
template <class Line, class Limits>
__global__ void write_pairs(const Line* first,
                            std::size_t count,
                            const Line* second,
                            int second_count,
                            Limits limits,
                            const std::int64_t* offsets,
                            int* partners) {
  const std::size_t index = thread_index();
  if (index >= count) return;
  const Line line = first[index];
  int* next = partners + offsets[index];
  for (int other = 0; other < second_count; ++other) {
    if (is_pair(line, second[other], limits)) *next++ = other;
  }
}

}  // namespace

template <class Line, class Limits>
KeptPairs pairs_on_device(const std::vector<Line>& first,
                          const std::vector<Line>& second,
                          const Limits& limits,
                          std::pmr::memory_resource& memory,
                          int device) {
  require_device(device, kStage);
  const CurrentDevice current(device);
  start_on(current, kStage);

  const std::size_t count = first.size();
  const int second_count = static_cast<int>(second.size());
  const DeviceBlock first_lines(memory, count * sizeof(Line));
  const DeviceBlock second_lines(memory, second.size() * sizeof(Line));
  const DeviceBlock counts(memory, count * sizeof(int));
  const DeviceBlock offsets(memory, count * sizeof(std::int64_t));
  upload(first.data(), count * sizeof(Line), first_lines.as<void>(), kStage);
  upload(second.data(), second.size() * sizeof(Line), second_lines.as<void>(), kStage);

  const auto for_each_launch = [&](auto launch) {
    for (std::size_t begin = 0; begin != count;) {
      const std::size_t end = launch_end(begin, count, 1, [&](std::size_t) { return second_count; });
      launch(begin, end - begin);
      begin = end;
    }
  };

  for_each_launch([&](std::size_t begin, std::size_t lines) {
    count_pairs<<<blocks_for(lines), kThreadsPerBlock>>>(first_lines.as<Line>() + begin, lines, second_lines.as<Line>(),
                                                         second_count, limits, counts.as<int>() + begin);
    check(cudaGetLastError(), kStage, "launch the count of the pairs");
  });

  KeptPairs kept;
  kept.counts.resize(count);
  check(cudaMemcpy(kept.counts.data(), counts.as<void>(), count * sizeof(int), cudaMemcpyDeviceToHost), kStage,
        "download the counts");
  std::vector<std::int64_t> starts(count);
  std::int64_t pairs = 0;
  for (std::size_t line = 0; line != count; ++line) {
    starts[line] = pairs;
    pairs += kept.counts[line];
  }
  if (pairs == 0) return kept;

  const std::size_t bytes = static_cast<std::size_t>(pairs) * sizeof(int);
  const DeviceBlock partners(memory, bytes);
  upload(starts.data(), count * sizeof(std::int64_t), offsets.as<void>(), kStage);
  for_each_launch([&](std::size_t begin, std::size_t lines) {
    write_pairs<<<blocks_for(lines), kThreadsPerBlock>>>(
        first_lines.as<Line>() + begin, lines, second_lines.template as<Line>(), second_count, limits,
        offsets.as<std::int64_t>() + begin, partners.template as<int>());
    check(cudaGetLastError(), kStage, "launch the writing of the pairs");
  });
  kept.partners.resize(static_cast<std::size_t>(pairs));
  check(cudaMemcpy(kept.partners.data(), partners.as<void>(), bytes, cudaMemcpyDeviceToHost), kStage,
        "download the pairs");
  return kept;
}

template KeptPairs pairs_on_device<StereoLine, StereoLimits>(const std::vector<StereoLine>&,
                                                             const std::vector<StereoLine>&,
                                                             const StereoLimits&,
                                                             std::pmr::memory_resource&,
                                                             int);
template KeptPairs pairs_on_device<MotionLine, MotionLimits>(const std::vector<MotionLine>&,
                                                             const std::vector<MotionLine>&,
                                                             const MotionLimits&,
                                                             std::pmr::memory_resource&,
                                                             int);

}  // namespace detail
}  // namespace lsfm
