//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "chain_kernel.hpp"
#include "index_steps.cuh"
#include "line_rules.hpp"
#include <thrust/functional.h>
#include <thrust/scan.h>
#include <thrust/system_error.h>

#include <stdexcept>
#include <string>

namespace lsfm {
namespace detail {
namespace {

struct FindSuccessor {
  EdgeView view;
  int* successors;

  __device__ void operator()(int pixel) const {
    successors[pixel] = successor_of(view, pixel % view.cols, pixel / view.cols);
  }
};

struct IsEdge {
  EdgeView view;

  __host__ __device__ bool operator()(int pixel) const {
    return view.direction(pixel % view.cols, pixel / view.cols) >= 0;
  }
};

// From here on an edge pixel goes by its number among the edge pixels in row-major order, so comparing two numbers
// compares the pixels' positions.

struct NumberEdge {
  const int* pixels;
  int* numbers;

  __device__ void operator()(int edge) const { numbers[pixels[edge]] = edge; }
};

struct FindPrevious {
  EdgeView view;
  const int* successors;
  const int* pixels;
  const int* numbers;
  int* previous;

  __device__ void operator()(int edge) const {
    const int kept = predecessor_of(view, successors, pixels[edge] % view.cols, pixels[edge] / view.cols);
    previous[edge] = kept < 0 ? -1 : numbers[kept];
  }
};

/// @brief What an edge pixel knows about the pixels before it, up to some number of steps back.
struct Reach {
  int head;      // the pixel that many steps back, or the head of the chain once that is reached
  int rank;      // the steps to it
  int smallest;  // the smallest number on the way; only looked at on a cycle
};

struct StartReach {
  const int* previous;
  Reach* reach;

  __device__ void operator()(int edge) const {
    const bool linked = previous[edge] >= 0;
    reach[edge] = Reach{linked ? previous[edge] : edge, linked ? 1 : 0, edge};
  }
};

/// @brief Look twice as far back.
struct DoubleReach {
  const Reach* from;
  Reach* to;

  __device__ void operator()(int edge) const {
    const Reach here = from[edge];
    const Reach there = from[here.head];
    // On a cycle the rank grows to the number of steps taken, at most 2^30.
    to[edge] = Reach{there.head, here.rank + there.rank, min(here.smallest, there.smallest)};
  }
};

struct CutCycle {
  const Reach* reach;
  int* previous;
  int* cuts;

  __device__ void operator()(int edge) const {
    // Only a cycle has no head. One pixel of a cycle is its smallest, so no other thread writes what this one reads.
    if (reach[edge].smallest != edge || previous[reach[edge].head] < 0) return;
    previous[edge] = -1;
    atomicAdd(cuts, 1);
  }
};

struct MeasureChain {
  EdgeView view;
  const int* pixels;
  const Reach* reach;
  int* lengths;
  int* strengths;

  __device__ void operator()(int edge) const {
    const int head = reach[edge].head;
    atomicAdd(&lengths[head], 1);
    atomicMax(&strengths[head], view.magnitude(pixels[edge] % view.cols, pixels[edge] / view.cols));
  }
};

struct PlaceEdge {
  const Reach* reach;
  const int* offsets;
  int* ordered;

  __device__ void operator()(int edge) const { ordered[offsets[reach[edge].head] + reach[edge].rank] = edge; }
};

/// @brief The point of an edge pixel.
struct PointOf {
  const int* pixels;
  int cols;

  __device__ ChainPoint operator()(int edge) const {
    return ChainPoint{static_cast<short>(pixels[edge] % cols), static_cast<short>(pixels[edge] / cols)};
  }
};

struct FindCorner {
  PointOf point_of;
  const Reach* reach;
  const int* lengths;
  const int* ordered;
  int* others;  // receives the position itself, or -1 for a corner

  __device__ void operator()(int position) const {
    const Reach& here = reach[ordered[position]];
    const bool inner = here.rank > 0 && here.rank + 1 < lengths[here.head];
    const bool corner = inner && is_corner(point_of(ordered[position - 1]), point_of(ordered[position]),
                                           point_of(ordered[position + 1]));
    others[position] = corner ? -1 : position;
  }
};

struct CountKept {
  const Reach* reach;
  const int* ordered;
  const int* last_others;
  int* kept;

  __device__ void operator()(int position) const {
    // A point that is no corner is its own last one, at the even distance 0.
    if (keeps_corner(position, last_others[position])) atomicAdd(&kept[reach[ordered[position]].head], 1);
  }
};

struct SelectPoint {
  const Reach* reach;
  const int* ordered;
  const int* last_others;
  const int* kept;
  const int* strengths;
  int min_pixels;
  int high;
  int* selected;

  __device__ void operator()(int position) const {
    const int head = reach[ordered[position]].head;
    const bool stays =
        keeps_corner(position, last_others[position]) && is_kept_chain(kept[head], strengths[head], min_pixels, high);
    selected[position] = stays ? 1 : 0;
  }
};

struct WritePoint {
  PointOf point_of;
  const int* ordered;
  const int* targets;  // the selected points before each position, and behind the last one
  ChainPoint* points;

  __device__ void operator()(int position) const {
    if (targets[position] != targets[position + 1]) points[targets[position]] = point_of(ordered[position]);
  }
};

struct EndChain {
  const Reach* reach;
  const int* offsets;
  const int* kept;
  const int* strengths;
  const int* targets;
  int min_pixels;
  int high;
  int* ends;

  __device__ void operator()(int edge) const {
    if (reach[edge].rank != 0 || !is_kept_chain(kept[edge], strengths[edge], min_pixels, high)) return;
    // The first point of a chain is no corner, so it is selected.
    const int begin = targets[offsets[edge]];
    ends[begin] = begin + kept[edge];
  }
};

/// @brief Find the head of every edge pixel's chain and its rank, by doubling the steps looked back.
/// @return The one of the two arrays that holds the result.
Reach* find_heads(const int* previous, int edges, Reach* reach, Reach* spare) {
  for_each_index(edges, StartReach{previous, reach}, "launch the kernel that starts the ranking");
  for (long long steps = 1; steps < edges; steps *= 2) {
    for_each_index(edges, DoubleReach{reach, spare}, "launch the ranking kernel");
    Reach* const next = spare;
    spare = reach;
    reach = next;
  }
  return reach;
}

ChainCounts link(const EdgeView& view,
                 int min_pixels,
                 int high,
                 std::pmr::memory_resource& memory,
                 ChainPoint* points,
                 PointRange* chains) {
  ScratchAllocator scratch{&memory};
  const int size = view.rows * view.cols;
  const DeviceArray<int> successors(memory, size);
  const DeviceArray<int> pixels(memory, size);
  const DeviceArray<int> numbers(memory, size);
  for_each_index(size, FindSuccessor{view, successors.get()}, "launch the kernel that finds successors");
  const auto first = thrust::make_counting_iterator(0);
  // copy_if is stable, so the pixels stay in row-major order.
  const int* const last = thrust::copy_if(thrust::cuda::par(scratch), first, first + size, pixels.get(), IsEdge{view});
  const int edges = static_cast<int>(last - pixels.get());
  if (edges == 0) return ChainCounts{};

  const DeviceArray<int> previous(memory, edges);
  for_each_index(edges, NumberEdge{pixels.get(), numbers.get()}, "launch the kernel that numbers the edges");
  for_each_index(edges, FindPrevious{view, successors.get(), pixels.get(), numbers.get(), previous.get()},
                 "launch the kernel that finds predecessors");

  const DeviceArray<Reach> first_reach(memory, edges);
  const DeviceArray<Reach> second_reach(memory, edges);
  const DeviceArray<int> cuts(memory, 1);
  const Reach* reach = find_heads(previous.get(), edges, first_reach.get(), second_reach.get());
  fill_bytes(cuts.get(), 0, 1);
  for_each_index(edges, CutCycle{reach, previous.get(), cuts.get()}, "launch the kernel that cuts cycles");
  if (read_value(cuts.get()) > 0) {
    reach = find_heads(previous.get(), edges, first_reach.get(), second_reach.get());
  }

  // Per chain, at the number of its head.
  const DeviceArray<int> lengths(memory, edges);
  const DeviceArray<int> strengths(memory, edges);
  const DeviceArray<int> offsets(memory, edges);
  const DeviceArray<int> kept(memory, edges);
  // Per position in the list of all chains, one after another by ascending head.
  const DeviceArray<int> ordered(memory, edges);
  const DeviceArray<int> last_others(memory, edges);
  const DeviceArray<int> targets(memory, edges + 1);
  const PointOf point_of{pixels.get(), view.cols};

  fill_bytes(lengths.get(), 0, edges);
  fill_bytes(strengths.get(), 0, edges);
  for_each_index(edges, MeasureChain{view, pixels.get(), reach, lengths.get(), strengths.get()},
                 "launch the kernel that measures chains");
  thrust::exclusive_scan(thrust::cuda::par(scratch), lengths.get(), lengths.get() + edges, offsets.get());
  for_each_index(edges, PlaceEdge{reach, offsets.get(), ordered.get()}, "launch the ordering kernel");

  // The largest position that is no corner so far lies in the same chain, since the first point of a chain is none.
  for_each_index(edges, FindCorner{point_of, reach, lengths.get(), ordered.get(), last_others.get()},
                 "launch the corner kernel");
  thrust::inclusive_scan(thrust::cuda::par(scratch), last_others.get(), last_others.get() + edges, last_others.get(),
                         thrust::maximum<int>());
  fill_bytes(kept.get(), 0, edges);
  for_each_index(edges, CountKept{reach, ordered.get(), last_others.get(), kept.get()},
                 "launch the kernel that counts points");
  for_each_index(edges,
                 SelectPoint{reach, ordered.get(), last_others.get(), kept.get(), strengths.get(), min_pixels, high,
                             targets.get()},
                 "launch the kernel that selects points");
  fill_bytes(targets.get() + edges, 0, 1);
  thrust::exclusive_scan(thrust::cuda::par(scratch), targets.get(), targets.get() + edges + 1, targets.get());

  ChainCounts counts;
  counts.points = read_value(targets.get() + edges);
  if (counts.points == 0) return counts;
  for_each_index(edges, WritePoint{point_of, ordered.get(), targets.get(), points},
                 "launch the kernel that writes points");
  const DeviceArray<int> ends(memory, counts.points);
  fill_bytes(ends.get(), 0, counts.points);
  for_each_index(
      edges, EndChain{reach, offsets.get(), kept.get(), strengths.get(), targets.get(), min_pixels, high, ends.get()},
      "launch the kernel that ends chains");
  counts.chains = list_ranges(ends.get(), counts.points, memory, chains);
  return counts;
}

}  // namespace

ChainCounts link_on_device(DeviceImage<const signed char> direction_map,
                           DeviceImage<const int> magnitude,
                           int rows,
                           int cols,
                           int min_pixels,
                           int high,
                           std::pmr::memory_resource& memory,
                           ChainPoint* points,
                           PointRange* chains) {
  // An error an earlier, unrelated call left behind is not this one's.
  static_cast<void>(cudaGetLastError());
  EdgeView view;
  view.direction_map = direction_map.data;
  view.direction_step = static_cast<long long>(direction_map.step);
  view.magnitude_map = magnitude.data;
  view.magnitude_step = static_cast<long long>(magnitude.step / sizeof(int));
  view.rows = rows;
  view.cols = cols;
  try {
    return link(view, min_pixels, high, memory, points, chains);
  } catch (const thrust::system_error& error) {
    static_cast<void>(cudaGetLastError());
    throw std::runtime_error(std::string(kChainStage) + ": cannot link the edges: " + error.what());
  }
}

}  // namespace detail
}  // namespace lsfm
