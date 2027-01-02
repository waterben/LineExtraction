//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_pairs.hpp
/// @brief What the stereo and the motion line filter compare of a line, and their tests of a pair, for the host and a
/// device alike.

#pragma once

#include <cmath>
#include <cstdint>

/// @brief Marks a function that nvcc compiles for the host and for a device.
#if defined(__CUDACC__)
#  define LSFM_LINE_PAIRS_FUNCTION __host__ __device__ inline
#else
#  define LSFM_LINE_PAIRS_FUNCTION inline
#endif

namespace lsfm {
namespace detail {

/// @brief The values of a line `StereoLineFilter` compares.
struct StereoLine {
  float begin_y = 0;   ///< @brief The y of the start point
  float end_y = 0;     ///< @brief The y of the end point
  float middle_x = 0;  ///< @brief The x halfway between the end points
  float angle = 0;     ///< @brief The direction in degrees
  float overlap = 0;   ///< @brief The overlap in y the line asks for: its height times the smallest ratio
  int first_bin = 0;   ///< @brief The first height bin it crosses
  int end_bin = 0;     ///< @brief The bin after the last one it crosses
  int quadrant = 0;    ///< @brief The quadrant of its direction, 0 to 3
};

/// @brief The limits of a stereo pair.
struct StereoLimits {
  float max_disparity = 0;  ///< @brief The largest disparity of the middles in pixels
  float angle = 0;          ///< @brief The largest difference of the directions in degrees
};

/// @brief Whether `StereoLineFilter::create` keeps a pair: the lines share a bin and `filter` accepts them.
///
/// The function compares and subtracts, and no compiler can fuse any of it.
/// @param left The line of the left image
/// @param right The line of the right image
/// @param limits The limits
/// @return True when the pair is kept
LSFM_LINE_PAIRS_FUNCTION bool is_pair(const StereoLine& left, const StereoLine& right, const StereoLimits& limits) {
  if (left.quadrant != right.quadrant) return false;
  const int first_shared = left.first_bin > right.first_bin ? left.first_bin : right.first_bin;
  const int end_shared = left.end_bin < right.end_bin ? left.end_bin : right.end_bin;
  if (first_shared >= end_shared) return false;

  if (left.middle_x < right.middle_x) return false;
  if (left.middle_x - right.middle_x > limits.max_disparity) return false;

  float turn = fabsf(left.angle - right.angle);
  if (turn > 180.0F) turn = fabsf(turn - 360.0F);
  if (turn > limits.angle) return false;

  const bool overlap_down = left.begin_y <= right.end_y && right.begin_y <= left.end_y;
  const bool overlap_up = left.begin_y >= right.end_y && right.begin_y >= left.end_y;
  if (!overlap_down && !overlap_up) return false;
  const float overlap =
      right.begin_y > left.begin_y ? fabsf(left.end_y - right.begin_y) : fabsf(right.end_y - left.begin_y);
  return !(overlap < left.overlap && overlap < right.overlap);
}

constexpr int kMotionBins = 12;      ///< @brief The bins of `MotionLineFilter` in x, in y and of the direction
constexpr int kMotionCellWords = 3;  ///< @brief The words of a set of cells of the grid, a bit for each

/// @brief The values of a line `MotionLineFilter` compares.
struct MotionLine {
  /// @brief The cells of the grid: for a line of the previous frame those it crosses, for one of the new frame those
  /// and their neighbors
  std::uint64_t cells[kMotionCellWords] = {};
  /// @brief The bins of the direction, a bit for each: one for a line of the previous frame, three for one of the new
  std::uint32_t angle_bins = 0;
  float angle = 0;    ///< @brief The direction in degrees
  float begin_x = 0;  ///< @brief The x of the start point
  float begin_y = 0;  ///< @brief The y of the start point
  float end_x = 0;    ///< @brief The x of the end point
  float end_y = 0;    ///< @brief The y of the end point
};

/// @brief The limits of a motion pair.
struct MotionLimits {
  float angle = 0;     ///< @brief The largest difference of the directions in degrees
  float distance = 0;  ///< @brief The largest distance of the start or of the end points in pixels, 0 for no limit
};

/// @brief Whether two points are farther apart than a distance, as `std::hypot` in `float` tells it.
///
/// The squares are exact in `double`, so it does not matter whether a compiler fuses their sum.
/// @param dx The difference of the points in x
/// @param dy The difference of the points in y
/// @param distance The distance
/// @return True when they are farther apart
LSFM_LINE_PAIRS_FUNCTION bool is_farther(float dx, float dy, float distance) {
  const double x = dx;
  const double y = dy;
  return static_cast<float>(sqrt(x * x + y * y)) > distance;
}

/// @brief Whether `MotionLineFilter::create` keeps a pair: the lines share a bin and `filter` accepts them.
/// @param current The line of the new frame
/// @param previous The moved line of the previous frame
/// @param limits The limits
/// @return True when the pair is kept
LSFM_LINE_PAIRS_FUNCTION bool is_pair(const MotionLine& current,
                                      const MotionLine& previous,
                                      const MotionLimits& limits) {
  if ((current.angle_bins & previous.angle_bins) == 0) return false;
  std::uint64_t shared = 0;
  for (int word = 0; word < kMotionCellWords; ++word) shared |= current.cells[word] & previous.cells[word];
  if (shared == 0) return false;

  // One near end is enough.
  if (limits.distance > 0 &&
      is_farther(current.begin_x - previous.begin_x, current.begin_y - previous.begin_y, limits.distance) &&
      is_farther(current.end_x - previous.end_x, current.end_y - previous.end_y, limits.distance)) {
    return false;
  }

  float turn = fabsf(current.angle - previous.angle);
  if (turn > 180.0F) turn = 360.0F - turn;
  return !(turn > limits.angle);
}

}  // namespace detail
}  // namespace lsfm
