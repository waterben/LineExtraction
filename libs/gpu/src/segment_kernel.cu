//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "index_steps.cuh"
#include "line_rules.hpp"
#include "segment_kernel.hpp"
#include <thrust/functional.h>
#include <thrust/scan.h>
#include <thrust/system_error.h>
#include <thrust/transform_scan.h>

#include <stdexcept>
#include <string>
#include <utility>

namespace lsfm {
namespace detail {
namespace {

struct MarkChain {
  const PointRange* chains;
  int* chain_of;

  __device__ void operator()(int chain) const { chain_of[chains[chain].begin] = chain; }
};

/// @brief Find the chain of every point.
/// @param chains The chains: by ascending begin, together covering every point once.
/// @param chain_count Their number.
/// @param point_count The number of points.
/// @param scratch Device memory for the scan.
/// @param chain_of Receives the number of the chain of every point.
void find_chains(const PointRange* chains,
                 int chain_count,
                 int point_count,
                 ScratchAllocator& scratch,
                 int* chain_of,
                 StreamHandle stream) {
  fill_bytes(chain_of, 0, point_count, stream);
  for_each_index(chain_count, MarkChain{chains, chain_of}, "launch the kernel that marks the chains", stream);
  thrust::inclusive_scan(thrust::cuda::par(scratch).on(stream), chain_of, chain_of + point_count, chain_of,
                         thrust::maximum<int>());
}

// ----- Cutting at corners ------------------------------------------------------------------------------------------

/// @brief Marks the first point of every chain and the points the corner rule cuts before.
struct MarkPieces {
  const ChainPoint* points;
  const PointRange* chains;
  const int* chain_of;
  int* marks;

  __device__ void operator()(int point) const {
    const PointRange chain = chains[chain_of[point]];
    if (point == chain.begin) marks[point] = kChainBegin;
    // Two points may mark the same one, which is no first one of a chain; both write the same value.
    const int cut = corner_cut(points, chain.begin, chain.end, point);
    if (cut >= 0) marks[cut] = kCorner;
  }
};

struct BeginsPiece {
  const int* marks;

  __host__ __device__ bool operator()(int point) const { return begins_piece(marks, point); }
};

/// @brief Ends every piece where the next one begins.
struct EndPiece {
  const int* begins;  // the first point of every piece
  int count;
  int point_count;
  PointRange* pieces;

  __device__ void operator()(int piece) const {
    pieces[piece] = PointRange{begins[piece], piece + 1 < count ? begins[piece + 1] : point_count};
  }
};

int cut(const ChainPoint* points,
        int point_count,
        const PointRange* chains,
        int chain_count,
        std::pmr::memory_resource& memory,
        PointRange* pieces,
        StreamHandle stream) {
  ScratchAllocator scratch{&memory};
  const DeviceArray<int> chain_of(memory, point_count);
  const DeviceArray<int> marks(memory, point_count);
  const DeviceArray<int> begins(memory, point_count);
  find_chains(chains, chain_count, point_count, scratch, chain_of.get(), stream);
  fill_bytes(marks.get(), 0, point_count, stream);
  for_each_index(point_count, MarkPieces{points, chains, chain_of.get(), marks.get()},
                 "launch the kernel that finds sharp corners", stream);
  const auto first = thrust::make_counting_iterator(0);
  const int* const last = thrust::copy_if(thrust::cuda::par(scratch).on(stream), first, first + point_count,
                                          begins.get(), BeginsPiece{marks.get()});
  const int count = static_cast<int>(last - begins.get());
  for_each_index(count, EndPiece{begins.get(), count, point_count, pieces}, "launch the kernel that ends pieces",
                 stream);
  return count;
}

// ----- Splitting -----------------------------------------------------------------------------------------------------

/// @brief Takes the ranges a level makes: one that is final is noted, one to examine becomes the next level's.
struct NextLevel {
  int min_pixels;
  float error_distance;
  PointRange* open;  // the ranges the next level examines, in no particular order
  int* open_count;
  int* ends;  // for every point the end of the final range that begins there, or 0

  /// @return The place of the range in the next level, or -1.
  __device__ int take(PointRange range) const {
    switch (range_action(range.end - range.begin, min_pixels, error_distance)) {
      case RangeAction::kDrop:
        return -1;
      case RangeAction::kKeep:
        ends[range.begin] = range.end;
        return -1;
      case RangeAction::kExamine:
        break;
    }
    const int place = atomicAdd(open_count, 1);
    open[place] = range;
    return place;
  }
};

/// @brief Whether a point lies between the end points of a range.
__device__ bool is_inner(PointRange range, int point) { return point > range.begin && point < range.end - 1; }

struct TakeChain {
  NextLevel next;
  const PointRange* chains;
  int* places;

  __device__ void operator()(int chain) const { places[chain] = next.take(chains[chain]); }
};

/// @brief Gives every point the range of the first level whose inner point it is.
struct FirstOwner {
  const int* places;
  const PointRange* open;
  int* owners;  // the chain of every point, then its range or -1

  __device__ void operator()(int point) const {
    const int place = places[owners[point]];
    owners[point] = place >= 0 && is_inner(open[place], point) ? place : -1;
  }
};

/// @brief Offers every inner point's distance to its range. Ranges share end points at most, so a point has one range.
struct OfferDistance {
  const ChainPoint* points;
  const PointRange* open;
  const int* owners;
  unsigned long long* farthest;

  __device__ void operator()(int point) const {
    const int owner = owners[point];
    if (owner < 0) return;
    const PointRange range = open[owner];
    // Below 2^32, since every coordinate is below 2^15.
    const long long distance = chord_distance(points[range.begin], points[range.end - 1], points[point]);
    if (distance == 0) return;
    // The greater distance wins, and among equal ones the smaller index.
    const unsigned long long offer =
        (static_cast<unsigned long long>(distance) << 32) | (0xFFFFFFFFULL - static_cast<unsigned long long>(point));
    atomicMax(&farthest[owner], offer);
  }
};

/// @brief The places of a split range's two parts in the next level, or -1.
struct Parts {
  int left;
  int right;
};

struct SplitRange {
  NextLevel next;
  const ChainPoint* points;
  const PointRange* open;
  const unsigned long long* farthest;
  Parts* parts;

  __device__ void operator()(int place) const {
    const PointRange range = open[place];
    const unsigned long long best = farthest[place];
    const int point = best == 0 ? range.begin : static_cast<int>(0xFFFFFFFFULL - (best & 0xFFFFFFFFULL));
    const Split split = split_range(points, range.begin, range.end, point, next.error_distance);
    parts[place] = Parts{-1, -1};
    if (!split.split) {
      next.ends[range.begin] = range.end;
      return;
    }
    parts[place].left = next.take(PointRange{range.begin, split.left_end});
    parts[place].right = next.take(PointRange{split.right_begin, range.end});
  }
};

struct NextOwner {
  const Parts* parts;
  const PointRange* next_open;
  int* owners;

  __device__ void operator()(int point) const {
    if (owners[point] < 0) return;
    const Parts of = parts[owners[point]];
    int owner = -1;
    if (of.left >= 0 && is_inner(next_open[of.left], point)) owner = of.left;
    if (of.right >= 0 && is_inner(next_open[of.right], point)) owner = of.right;
    owners[point] = owner;
  }
};

int split(const ChainPoint* points,
          int point_count,
          const PointRange* chains,
          int chain_count,
          int min_pixels,
          float error_distance,
          std::pmr::memory_resource& memory,
          PointRange* ranges,
          StreamHandle stream) {
  ScratchAllocator scratch{&memory};
  // Every range begins at another point, so no level has more ranges than there are points.
  const DeviceArray<PointRange> first_open(memory, point_count);
  const DeviceArray<PointRange> second_open(memory, point_count);
  const DeviceArray<unsigned long long> farthest(memory, point_count);
  const DeviceArray<Parts> parts(memory, point_count);
  const DeviceArray<int> places(memory, chain_count);
  const DeviceArray<int> owners(memory, point_count);
  const DeviceArray<int> ends(memory, point_count);
  const DeviceArray<int> open_count(memory, 1);
  PointRange* open = first_open.get();
  PointRange* next_open = second_open.get();

  fill_bytes(ends.get(), 0, point_count, stream);
  fill_bytes(open_count.get(), 0, 1, stream);
  const NextLevel first{min_pixels, error_distance, open, open_count.get(), ends.get()};
  for_each_index(chain_count, TakeChain{first, chains, places.get()}, "launch the kernel that takes the chains",
                 stream);
  find_chains(chains, chain_count, point_count, scratch, owners.get(), stream);
  for_each_index(point_count, FirstOwner{places.get(), open, owners.get()}, "launch the first kernel of the split",
                 stream);

  for (int count = read_value(open_count.get(), stream); count > 0; count = read_value(open_count.get(), stream)) {
    fill_bytes(farthest.get(), 0, count, stream);
    for_each_index(point_count, OfferDistance{points, open, owners.get(), farthest.get()}, "launch the distance kernel",
                   stream);
    fill_bytes(open_count.get(), 0, 1, stream);
    const NextLevel next{min_pixels, error_distance, next_open, open_count.get(), ends.get()};
    for_each_index(count, SplitRange{next, points, open, farthest.get(), parts.get()}, "launch the splitting kernel",
                   stream);
    for_each_index(point_count, NextOwner{parts.get(), next_open, owners.get()},
                   "launch the kernel that hands points on", stream);
    std::swap(open, next_open);
  }
  return list_ranges(ends.get(), point_count, memory, ranges, stream);
}

// ----- Fitting -------------------------------------------------------------------------------------------------------

/// @brief The sums of one point, and none for the place behind the last one.
struct SumsOfPoint {
  const ChainPoint* points;
  int count;

  __host__ __device__ FitSums operator()(int point) const {
    FitSums sums;
    if (point < count) add_point(sums, points[point].x, points[point].y);
    return sums;
  }
};

struct AddSums {
  __host__ __device__ FitSums operator()(const FitSums& a, const FitSums& b) const {
    return FitSums{a.n + b.n, a.x + b.x, a.y + b.y, a.xx + b.xx, a.xy + b.xy, a.yy + b.yy};
  }
};

struct FitRange {
  const ChainPoint* points;
  const PointRange* ranges;
  const FitSums* before;
  FittedRange* fitted;

  __device__ void operator()(int index) const {
    const PointRange range = ranges[index];
    const ChainPoint origin = points[range.begin];
    const FittedLine line =
        line_from_sums(sums_between(before[range.begin], before[range.end], origin.x, origin.y), origin.x, origin.y);
    fitted[index] = FittedRange{range, line.nx, line.ny, line.cx, line.cy};
  }
};

}  // namespace

int cut_on_device(const ChainPoint* points,
                  int point_count,
                  const PointRange* chains,
                  int chain_count,
                  std::pmr::memory_resource& memory,
                  PointRange* pieces,
                  StreamHandle stream) {
  if (point_count == 0 || chain_count == 0) return 0;
  // An error an earlier, unrelated call left behind is not this one's.
  static_cast<void>(cudaGetLastError());
  try {
    return cut(points, point_count, chains, chain_count, memory, pieces, stream);
  } catch (const thrust::system_error& error) {
    static_cast<void>(cudaGetLastError());
    throw std::runtime_error(std::string(kChainStage) + ": cannot cut the chains: " + error.what());
  }
}

int split_on_device(const ChainPoint* points,
                    int point_count,
                    const PointRange* chains,
                    int chain_count,
                    int min_pixels,
                    float error_distance,
                    std::pmr::memory_resource& memory,
                    PointRange* ranges,
                    StreamHandle stream) {
  if (point_count == 0 || chain_count == 0) return 0;
  // An error an earlier, unrelated call left behind is not this one's.
  static_cast<void>(cudaGetLastError());
  try {
    return split(points, point_count, chains, chain_count, min_pixels, error_distance, memory, ranges, stream);
  } catch (const thrust::system_error& error) {
    static_cast<void>(cudaGetLastError());
    throw std::runtime_error(std::string(kChainStage) + ": cannot split the chains: " + error.what());
  }
}

void fit_on_device(const ChainPoint* points,
                   int point_count,
                   const PointRange* ranges,
                   int range_count,
                   std::pmr::memory_resource& memory,
                   FittedRange* fitted,
                   StreamHandle stream) {
  if (range_count == 0) return;
  static_cast<void>(cudaGetLastError());
  try {
    ScratchAllocator scratch{&memory};
    const DeviceArray<FitSums> before(memory, point_count + 1);
    const auto first = thrust::make_counting_iterator(0);
    thrust::transform_exclusive_scan(thrust::cuda::par(scratch).on(stream), first, first + point_count + 1,
                                     before.get(), SumsOfPoint{points, point_count}, FitSums{}, AddSums{});
    for_each_index(range_count, FitRange{points, ranges, before.get(), fitted}, "launch the fitting kernel", stream);
  } catch (const thrust::system_error& error) {
    static_cast<void>(cudaGetLastError());
    throw std::runtime_error(std::string(kChainStage) + ": cannot fit the ranges: " + error.what());
  }
}

}  // namespace detail
}  // namespace lsfm
