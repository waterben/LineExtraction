//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "chain_kernel.hpp"
#include "index_steps.cuh"
#include "line_rules.hpp"
#include <cuda/atomic>
#include <thrust/functional.h>
#include <thrust/scan.h>
#include <thrust/system_error.h>

#include <stdexcept>
#include <string>

namespace lsfm {
namespace detail {
namespace {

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

/// @brief The point of an edge pixel.
struct PointOf {
  const int* pixels;
  int cols;

  __device__ ChainPoint operator()(int edge) const {
    return ChainPoint{static_cast<short>(pixels[edge] % cols), static_cast<short>(pixels[edge] / cols)};
  }
};

struct FindSuccessor {
  EdgeView view;
  PointOf point_of;
  const int* numbers;
  int* successors;
  unsigned char* claimed;

  __device__ void operator()(int edge) const {
    const ChainPoint point = point_of(edge);
    const int pixel = successor_of(view, point.x, point.y);
    const int successor = pixel < 0 ? -1 : numbers[pixel];
    successors[edge] = successor;
    if (successor >= 0) claimed[successor] = 1;
  }
};

struct ClaimSuccessor {
  EdgeView view;
  PointOf point_of;
  const int* successors;
  const unsigned char* claimed;
  unsigned long long* keys;

  __device__ void operator()(int edge) const {
    const int successor = successors[edge];
    if (successor < 0) return;
    atomicMax(&keys[successor], key_of_claim(view, point_of(edge), point_of(successor), claimed[edge] != 0, edge));
  }
};

/// @brief Claims the first pixel of a chain behind a gap for a pixel that found no successor.
///
/// No neighbor claims such a target, so its key is 0 before and the claims over gaps compete with each other only.
struct ClaimOverGap {
  EdgeView view;
  PointOf point_of;
  FirstOfChain is_first;
  const int* successors;
  int max_gap;
  unsigned long long* keys;

  __device__ void operator()(int edge) const {
    if (successors[edge] >= 0) return;
    const ChainPoint point = point_of(edge);
    const GapTarget target = gap_target(view, point.x, point.y, max_gap, is_first);
    if (target.index >= 0) atomicMax(&keys[is_first.numbers[target.index]], gap_key(target, edge));
  }
};

/// @brief What an edge pixel knows about the pixels before it, in one word that is read and written atomically, so that
/// a thread that reads it while another one writes it gets the old or the new state and never a mix of both.
///
/// The low half is the pixel it looks back to; the high half and the top bit of the low half depend on the step.
struct Look {
  static constexpr unsigned kDone = 1U << 31;

  __device__ static unsigned long long pack(unsigned low, unsigned high) {
    return static_cast<unsigned long long>(high) << 32 | low;
  }
  __device__ static unsigned low(unsigned long long look) { return static_cast<unsigned>(look); }
  __device__ static unsigned high(unsigned long long look) { return static_cast<unsigned>(look >> 32); }
  __device__ static int target(unsigned long long look) { return static_cast<int>(low(look) & ~kDone); }
  __device__ static bool done(unsigned long long look) { return (low(look) & kDone) != 0; }
  __device__ static unsigned long long read(unsigned long long* looks, int edge) {
    return Shared(looks[edge]).load(cuda::memory_order_relaxed);
  }
  __device__ static void write(unsigned long long* looks, int edge, unsigned long long look) {
    Shared(looks[edge]).store(look, cuda::memory_order_relaxed);
  }

 private:
  using Shared = cuda::atomic_ref<unsigned long long, cuda::thread_scope_device>;
};

// While the heads are looked for, the high half is the number of steps to the target, and `kDone` says that the target
// is the head of the chain.

/// @brief Look one step back, to the claimant that is kept.
struct StartLook {
  const int* listed;  // null for all pixels
  const unsigned long long* keys;
  unsigned long long* looks;

  __device__ void operator()(int index) const {
    const int edge = listed == nullptr ? index : listed[index];
    const unsigned long long key = keys[edge];
    looks[edge] = key == 0 ? Look::pack(static_cast<unsigned>(edge) | Look::kDone, 0)
                           : Look::pack(static_cast<unsigned>(claimant_of(key)), 1);
  }
};

/// @brief Look as far back as the target does, in addition, and list the pixel again if that is not the head.
///
/// Whatever state of the target a thread reads, the sum of both looks is a valid look, so no order matters.
struct LookFurther {
  const int* listed;  // null for all pixels
  unsigned long long* looks;
  int* unfinished;
  int* count;

  __device__ void operator()(int index) const {
    const int edge = listed == nullptr ? index : listed[index];
    const unsigned long long here = Look::read(looks, edge);
    if (Look::done(here)) return;
    const unsigned long long there = Look::read(looks, Look::target(here));
    Look::write(looks, edge, Look::pack(Look::low(there), Look::high(here) + Look::high(there)));
    if (!Look::done(there)) unfinished[atomicAdd(count, 1)] = edge;
  }
};

// On a cycle the high half is the smallest number on the way to the target, the pixel itself included.

struct StartCycle {
  const int* listed;
  const unsigned long long* keys;
  unsigned long long* looks;

  __device__ void operator()(int index) const {
    const int edge = listed[index];
    looks[edge] = Look::pack(static_cast<unsigned>(claimant_of(keys[edge])), static_cast<unsigned>(edge));
  }
};

struct FindSmallest {
  const int* listed;
  unsigned long long* looks;

  __device__ void operator()(int index) const {
    const unsigned long long here = Look::read(looks, listed[index]);
    const unsigned long long there = Look::read(looks, Look::target(here));
    Look::write(looks, listed[index], Look::pack(Look::low(there), min(Look::high(here), Look::high(there))));
  }
};

struct CutCycle {
  const int* listed;
  const unsigned long long* looks;
  unsigned long long* keys;

  __device__ void operator()(int index) const {
    const int edge = listed[index];
    if (Look::high(looks[edge]) == static_cast<unsigned>(edge)) keys[edge] = 0;
  }
};

/// @brief The head of an edge pixel's chain and the steps to it.
struct PlaceOf {
  const unsigned long long* looks;

  __device__ int head(int edge) const { return Look::target(looks[edge]); }
  __device__ int rank(int edge) const { return static_cast<int>(Look::high(looks[edge])); }
};

struct MeasureChain {
  EdgeView view;
  PointOf point_of;
  PlaceOf place_of;
  int* lengths;
  int* strengths;

  __device__ void operator()(int edge) const {
    const int head = place_of.head(edge);
    const ChainPoint point = point_of(edge);
    atomicAdd(&lengths[head], 1);
    atomicMax(&strengths[head], view.magnitude(point.x, point.y));
  }
};

/// @brief Drop the chains that cannot be kept, whichever corners go: most of them, so that the steps after this one
/// see few pixels.
struct DropChain {
  const int* strengths;
  int min_pixels;
  int high;
  int* lengths;

  __device__ void operator()(int edge) const {
    if (!is_kept_chain(lengths[edge], strengths[edge], min_pixels, high)) lengths[edge] = 0;
  }
};

struct PlaceEdge {
  PlaceOf place_of;
  const int* lengths;
  const int* offsets;
  int* ordered;

  __device__ void operator()(int edge) const {
    const int head = place_of.head(edge);
    if (lengths[head] != 0) ordered[offsets[head] + place_of.rank(edge)] = edge;
  }
};

struct FindCorner {
  PointOf point_of;
  PlaceOf place_of;
  const int* lengths;
  const int* ordered;
  int* others;  // receives the position itself, or -1 for a corner

  __device__ void operator()(int position) const {
    const int edge = ordered[position];
    const int rank = place_of.rank(edge);
    const bool inner = rank > 0 && rank + 1 < lengths[place_of.head(edge)];
    const bool corner =
        inner && is_corner(point_of(ordered[position - 1]), point_of(edge), point_of(ordered[position + 1]));
    others[position] = corner ? -1 : position;
  }
};

struct CountKept {
  PlaceOf place_of;
  const int* ordered;
  const int* last_others;
  int* kept;

  __device__ void operator()(int position) const {
    // A point that is no corner is its own last one, at the even distance 0.
    if (keeps_corner(position, last_others[position])) atomicAdd(&kept[place_of.head(ordered[position])], 1);
  }
};

struct SelectPoint {
  PlaceOf place_of;
  const int* ordered;
  const int* last_others;
  const int* kept;
  const int* strengths;
  int min_pixels;
  int high;
  int* selected;

  __device__ void operator()(int position) const {
    const int head = place_of.head(ordered[position]);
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
  PlaceOf place_of;
  const int* ordered;
  const int* kept;
  const int* strengths;
  const int* targets;
  int min_pixels;
  int high;
  int* ends;

  __device__ void operator()(int position) const {
    const int edge = ordered[position];
    if (place_of.rank(edge) != 0 || !is_kept_chain(kept[edge], strengths[edge], min_pixels, high)) return;
    // The first point of a chain is no corner, so it is selected.
    const int begin = targets[position];
    ends[begin] = begin + kept[edge];
  }
};

/// @brief Look back from the listed pixels until each has found the head of its chain or none finds one any more.
///
/// The target of the unfinished pixel nearest to its head is finished, so on every chain one finishes in each pass; and
/// since every pass at least doubles the steps, there are at most about log2 of the longest chain. Where a pass
/// finishes none, only cycles are left.
/// @param listed The pixels, or null for all.
/// @param count The number of them.
/// @param looks Their looks one step back.
/// @param lists Two arrays with room for them; `listed` may be the first of them.
/// @param counter Room for one counter.
/// @param left Receives the pixels that found no head, in one of the two arrays and in no order.
/// @return The number of pixels that found no head.
int find_heads(const int* listed,
               int count,
               unsigned long long* looks,
               int* const (&lists)[2],
               int* counter,
               int*& left,
               StreamHandle stream) {
  int* unfinished = lists[1];
  left = lists[0];
  while (count > 0) {
    fill_bytes(counter, 0, 1, stream);
    for_each_index(count, LookFurther{listed, looks, unfinished, counter}, "launch the ranking kernel", stream);
    const int before = count;
    count = read_value(counter, stream);
    left = unfinished;
    unfinished = unfinished == lists[0] ? lists[1] : lists[0];
    listed = left;
    if (count == before) break;
  }
  return count;
}

/// @brief Find the head of every edge pixel's chain and its rank, cutting each cycle before its smallest pixel.
/// @param edges The number of edge pixels.
/// @param keys The keys of the kept claims, 0 for none; the first pixel of a cycle loses its own.
/// @param memory Device memory for scratch.
/// @param looks Receives what `PlaceOf` reads.
void rank_edges(int edges,
                unsigned long long* keys,
                std::pmr::memory_resource& memory,
                unsigned long long* looks,
                StreamHandle stream) {
  const DeviceArray<int> first(memory, edges);
  const DeviceArray<int> second(memory, edges);
  const DeviceArray<int> counter(memory, 1);
  int* const lists[2] = {first.get(), second.get()};
  int* left = nullptr;
  for_each_index(edges, StartLook{nullptr, keys, looks}, "launch the kernel that starts the ranking", stream);
  const int cyclic = find_heads(nullptr, edges, looks, lists, counter.get(), left, stream);
  if (cyclic == 0) return;

  for_each_index(cyclic, StartCycle{left, keys, looks}, "launch the kernel that starts the cycles", stream);
  for (long long steps = 1; steps < cyclic; steps *= 2) {
    for_each_index(cyclic, FindSmallest{left, looks}, "launch the kernel that walks the cycles", stream);
  }
  for_each_index(cyclic, CutCycle{left, looks, keys}, "launch the kernel that cuts cycles", stream);
  for_each_index(cyclic, StartLook{left, keys, looks}, "launch the kernel that starts the ranking", stream);
  int* const other = left == lists[0] ? lists[1] : lists[0];
  int* const swapped[2] = {left, other};
  static_cast<void>(find_heads(left, cyclic, looks, swapped, counter.get(), left, stream));
}

ChainCounts link(const EdgeView& view,
                 int min_pixels,
                 int max_gap,
                 int high,
                 std::pmr::memory_resource& memory,
                 ChainPoint* points,
                 PointRange* chains,
                 StreamHandle stream) {
  ScratchAllocator scratch{&memory};
  const int size = view.rows * view.cols;
  const DeviceArray<int> pixels(memory, size);
  const auto first = thrust::make_counting_iterator(0);
  // copy_if is stable, so the pixels stay in row-major order.
  const int* const last =
      thrust::copy_if(thrust::cuda::par(scratch).on(stream), first, first + size, pixels.get(), IsEdge{view});
  const int edges = static_cast<int>(last - pixels.get());
  if (edges == 0) return ChainCounts{};

  const PointOf point_of{pixels.get(), view.cols};
  const DeviceArray<unsigned long long> keys(memory, edges);
  {
    const DeviceArray<int> numbers(memory, size);
    const DeviceArray<int> successors(memory, edges);
    const DeviceArray<unsigned char> claimed(memory, edges);
    fill_bytes(claimed.get(), 0, edges, stream);
    fill_bytes(keys.get(), 0, edges, stream);
    for_each_index(edges, NumberEdge{pixels.get(), numbers.get()}, "launch the kernel that numbers the edges", stream);
    for_each_index(edges, FindSuccessor{view, point_of, numbers.get(), successors.get(), claimed.get()},
                   "launch the kernel that finds successors", stream);
    for_each_index(edges, ClaimSuccessor{view, point_of, successors.get(), claimed.get(), keys.get()},
                   "launch the kernel that claims successors", stream);
    if (max_gap > 0) {
      const FirstOfChain is_first{numbers.get(), claimed.get()};
      for_each_index(edges, ClaimOverGap{view, point_of, is_first, successors.get(), max_gap, keys.get()},
                     "launch the kernel that searches gaps", stream);
    }
  }
  const DeviceArray<unsigned long long> looks(memory, edges);
  rank_edges(edges, keys.get(), memory, looks.get(), stream);
  const PlaceOf place_of{looks.get()};

  // Per chain, at the number of its head.
  const DeviceArray<int> lengths(memory, edges + 1);
  const DeviceArray<int> strengths(memory, edges);
  const DeviceArray<int> offsets(memory, edges + 1);
  fill_bytes(lengths.get(), 0, edges + 1, stream);
  fill_bytes(strengths.get(), 0, edges, stream);
  for_each_index(edges, MeasureChain{view, point_of, place_of, lengths.get(), strengths.get()},
                 "launch the kernel that measures chains", stream);
  for_each_index(edges, DropChain{strengths.get(), min_pixels, high, lengths.get()},
                 "launch the kernel that drops chains", stream);
  thrust::exclusive_scan(thrust::cuda::par(scratch).on(stream), lengths.get(), lengths.get() + edges + 1,
                         offsets.get());
  const int placed = read_value(offsets.get() + edges, stream);
  if (placed == 0) return ChainCounts{};

  // Per position in the list of the chains left, one after another by ascending head.
  const DeviceArray<int> ordered(memory, placed);
  const DeviceArray<int> last_others(memory, placed);
  const DeviceArray<int> targets(memory, placed + 1);
  const DeviceArray<int> kept(memory, edges);
  for_each_index(edges, PlaceEdge{place_of, lengths.get(), offsets.get(), ordered.get()}, "launch the ordering kernel",
                 stream);

  // The largest position that is no corner so far lies in the same chain, since the first point of a chain is none.
  for_each_index(placed, FindCorner{point_of, place_of, lengths.get(), ordered.get(), last_others.get()},
                 "launch the corner kernel", stream);
  thrust::inclusive_scan(thrust::cuda::par(scratch).on(stream), last_others.get(), last_others.get() + placed,
                         last_others.get(), thrust::maximum<int>());
  fill_bytes(kept.get(), 0, edges, stream);
  for_each_index(placed, CountKept{place_of, ordered.get(), last_others.get(), kept.get()},
                 "launch the kernel that counts points", stream);
  for_each_index(placed,
                 SelectPoint{place_of, ordered.get(), last_others.get(), kept.get(), strengths.get(), min_pixels, high,
                             targets.get()},
                 "launch the kernel that selects points", stream);
  fill_bytes(targets.get() + placed, 0, 1, stream);
  thrust::exclusive_scan(thrust::cuda::par(scratch).on(stream), targets.get(), targets.get() + placed + 1,
                         targets.get());

  ChainCounts counts;
  counts.points = read_value(targets.get() + placed, stream);
  if (counts.points == 0) return counts;
  for_each_index(placed, WritePoint{point_of, ordered.get(), targets.get(), points},
                 "launch the kernel that writes points", stream);
  const DeviceArray<int> ends(memory, counts.points);
  fill_bytes(ends.get(), 0, counts.points, stream);
  for_each_index(
      placed,
      EndChain{place_of, ordered.get(), kept.get(), strengths.get(), targets.get(), min_pixels, high, ends.get()},
      "launch the kernel that ends chains", stream);
  counts.chains = list_ranges(ends.get(), counts.points, memory, chains, stream);
  return counts;
}

}  // namespace

ChainCounts link_on_device(DeviceImage<const signed char> direction_map,
                           DeviceImage<const int> magnitude,
                           int rows,
                           int cols,
                           int min_pixels,
                           int max_gap,
                           int high,
                           std::pmr::memory_resource& memory,
                           ChainPoint* points,
                           PointRange* chains,
                           StreamHandle stream) {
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
    return link(view, min_pixels, max_gap, high, memory, points, chains, stream);
  } catch (const thrust::system_error& error) {
    static_cast<void>(cudaGetLastError());
    throw std::runtime_error(std::string(kChainStage) + ": cannot link the edges: " + error.what());
  }
}

}  // namespace detail
}  // namespace lsfm
