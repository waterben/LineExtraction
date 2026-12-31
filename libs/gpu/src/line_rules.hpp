//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_rules.hpp
/// @brief The rules of the line chains, for the CPU reference and for device code to compile alike.
///
/// Every rule reads a fixed neighborhood or one range of points. A point type is any type with members `x` and `y`.
/// The floating-point operations are `+`, `-`, `*`, `/` and the square root, with no fused multiply-add on a device.
/// A device therefore rounds as a host does whose compiler fuses none either, as on x86-64 without `-mfma`.

#pragma once

#include <cmath>
#include <cstdint>

#if defined(__CUDACC__)
#  define LSFM_HOST_DEVICE __host__ __device__
#else
#  define LSFM_HOST_DEVICE
#endif

namespace lsfm {
namespace detail {

/// @brief The sum of two numbers, rounded to the nearest.
/// @param a The first summand.
/// @param b The second summand.
/// @return `a + b`.
LSFM_HOST_DEVICE inline double add(double a, double b) {
#if defined(__CUDA_ARCH__)
  return __dadd_rn(a, b);
#else
  return a + b;
#endif
}

/// @brief The sum of two numbers, rounded to the nearest.
/// @param a The first summand.
/// @param b The second summand.
/// @return `a + b`.
LSFM_HOST_DEVICE inline float add(float a, float b) {
#if defined(__CUDA_ARCH__)
  return __fadd_rn(a, b);
#else
  return a + b;
#endif
}

/// @brief The product of two numbers, rounded to the nearest and never fused with a following sum.
/// @param a The first factor.
/// @param b The second factor.
/// @return `a * b`.
LSFM_HOST_DEVICE inline double mul(double a, double b) {
#if defined(__CUDA_ARCH__)
  return __dmul_rn(a, b);
#else
  return a * b;
#endif
}

/// @brief The product of two numbers, rounded to the nearest and never fused with a following sum.
/// @param a The first factor.
/// @param b The second factor.
/// @return `a * b`.
LSFM_HOST_DEVICE inline float mul(float a, float b) {
#if defined(__CUDA_ARCH__)
  return __fmul_rn(a, b);
#else
  return a * b;
#endif
}

// ----- Linking -------------------------------------------------------------------------------------------------------

// Direction 0 to 7 is a step to the left, then on in steps of 45 degrees towards the top, the right and the bottom.
// This is the numbering of LsdCC's edge map.

/// @brief The column offset of a step in a direction.
/// @param direction Any direction; it is taken modulo 8.
/// @return -1, 0 or 1.
LSFM_HOST_DEVICE inline int step_x(int direction) {
  const int steps[8] = {-1, -1, 0, 1, 1, 1, 0, -1};
  return steps[direction & 7];
}

/// @brief The row offset of a step in a direction.
/// @param direction Any direction; it is taken modulo 8.
/// @return -1, 0 or 1.
LSFM_HOST_DEVICE inline int step_y(int direction) {
  const int steps[8] = {0, -1, -1, -1, 0, 1, 1, 1};
  return steps[direction & 7];
}

/// @brief The direction of a step.
/// @param dx The column offset, -1 to 1.
/// @param dy The row offset, -1 to 1, not 0 together with `dx`.
/// @return 0 to 7, the direction whose `step_x` and `step_y` these are.
LSFM_HOST_DEVICE inline int direction_of_step(int dx, int dy) {
  const int directions[9] = {1, 2, 3, 0, 0, 4, 7, 6, 5};
  return directions[(dy + 1) * 3 + dx + 1];
}

/// @brief The number of 45 degree turns between two directions.
/// @param a The first direction.
/// @param b The second direction.
/// @return 0 to 4.
LSFM_HOST_DEVICE inline int cyclic_difference(int a, int b) {
  const int difference = (a - b) & 7;
  return difference > 4 ? 8 - difference : difference;
}

/// @brief The direction map and the magnitude, as the linking rules read them.
struct EdgeView {
  const signed char* direction_map = nullptr;  ///< @brief The directions as `FastNMS8` numbers them, -1 for no edge
  long long direction_step = 0;                ///< @brief The elements from one row of the directions to the next
  const int* magnitude_map = nullptr;          ///< @brief The squared magnitudes
  long long magnitude_step = 0;                ///< @brief The elements from one row of the magnitudes to the next
  int rows = 0;                                ///< @brief The rows of both maps
  int cols = 0;                                ///< @brief The columns of both maps

  /// @brief Whether a position lies in the maps.
  /// @param x The column.
  /// @param y The row.
  /// @return True inside.
  LSFM_HOST_DEVICE bool inside(int x, int y) const { return x >= 0 && y >= 0 && x < cols && y < rows; }

  /// @brief The direction of a pixel inside the maps.
  /// @param x The column.
  /// @param y The row.
  /// @return The direction as `step_x` numbers it, or -1 for a pixel that is no edge.
  LSFM_HOST_DEVICE int direction(int x, int y) const {
    const signed char stored = direction_map[y * direction_step + x];
    // FastNMS8 numbers the directions turned by 180 degrees.
    return stored < 0 ? -1 : stored ^ 4;
  }

  /// @brief The squared magnitude of a pixel inside the maps.
  /// @param x The column.
  /// @param y The row.
  /// @return The magnitude.
  LSFM_HOST_DEVICE int magnitude(int x, int y) const { return magnitude_map[y * magnitude_step + x]; }
};

/// @brief Whether the pixel at a position can follow a pixel of a direction.
/// @param view The edges.
/// @param x The column.
/// @param y The row.
/// @param direction The direction of the pixel before.
/// @return True for an edge pixel inside the maps whose direction differs by at most one turn.
LSFM_HOST_DEVICE inline bool can_follow(const EdgeView& view, int x, int y, int direction) {
  if (!view.inside(x, y)) return false;
  const int next = view.direction(x, y);
  return next >= 0 && cyclic_difference(direction, next) <= 1;
}

/// @brief The pixel an edge pixel claims as the next one of its chain.
///
/// For a horizontal or vertical direction, the pixel straight ahead if it can follow, else one of the two beside it. On
/// a diagonal the two pixels beside the straight one come first: the suppression can leave a diagonal edge two pixels
/// wide, and going straight there would link it into two interleaved chains that cut each other. Going around the
/// corners takes all its pixels into one chain, from which `keeps_corner` removes the surplus. Of the two pixels beside
/// the straight one, the one with the same direction is preferred, then the one with the greater magnitude, then the
/// turn towards the next higher direction.
///
/// Two pixels never claim each other. A step to a successor is within one turn of the pixel's direction, and the two
/// directions are within one turn of each other, so the step back would be within three turns of the step there.
/// @param view The edges.
/// @param x The column of an edge pixel.
/// @param y The row of an edge pixel.
/// @return The row-major index of the successor, or -1 for none or for a pixel that is no edge.
LSFM_HOST_DEVICE inline int successor_of(const EdgeView& view, int x, int y) {
  const int direction = view.direction(x, y);
  if (direction < 0) return -1;

  const int straight_x = x + step_x(direction);
  const int straight_y = y + step_y(direction);
  const bool straight = can_follow(view, straight_x, straight_y, direction);
  const int straight_index = straight ? straight_y * view.cols + straight_x : -1;
  if (straight && direction % 2 == 0) return straight_index;

  const int ax = x + step_x(direction + 1);
  const int ay = y + step_y(direction + 1);
  const int bx = x + step_x(direction + 7);
  const int by = y + step_y(direction + 7);
  const bool a = can_follow(view, ax, ay, direction);
  const bool b = can_follow(view, bx, by, direction);
  if (!a && !b) return straight_index;

  bool take_a = a;
  if (a && b) {
    const bool a_is_straight = view.direction(ax, ay) == direction;
    const bool b_is_straight = view.direction(bx, by) == direction;
    take_a = a_is_straight != b_is_straight ? a_is_straight : view.magnitude(ax, ay) >= view.magnitude(bx, by);
  }
  return take_a ? ay * view.cols + ax : by * view.cols + bx;
}

/// @brief What decides which of the pixels that claim the same successor is kept as the one before it.
///
/// The claimant with the greatest key is kept: one that some pixel claims itself, which on a staircase is the pixel
/// that continues the chain and not the corner pixel beside it; then the one with the smaller turn between its step and
/// the successor's direction; then the one with the greater magnitude; then the first one.
/// @param claimed Whether some pixel claims the claimant itself.
/// @param turn The turns between the claimant's step and the successor's direction, 0 to 2; more cannot occur, since
/// both are within one turn of the claimant's direction.
/// @param magnitude The claimant's squared magnitude.
/// @param number The number of the claimant among the edge pixels in row-major order, below 2^30.
/// @return The key, never 0 and different for every claimant; `claimant_of` gives the number back.
LSFM_HOST_DEVICE inline unsigned long long claim_key(bool claimed, int turn, int magnitude, int number) {
  return (claimed ? 1ULL : 0ULL) << 63 | static_cast<unsigned long long>(2 - turn) << 61 |
         static_cast<unsigned long long>(magnitude) << 30 | static_cast<unsigned long long>((1 << 30) - 1 - number);
}

/// @brief The claimant a key belongs to.
/// @param key What `claim_key` gave.
/// @return The number of the claimant.
LSFM_HOST_DEVICE inline int claimant_of(unsigned long long key) {
  constexpr int kLargest = (1 << 30) - 1;
  return kLargest - static_cast<int>(key & kLargest);
}

/// @brief The key of an edge pixel's claim on its successor.
/// @tparam Point A type with members `x` and `y`.
/// @param view The edges.
/// @param from The claimant.
/// @param to Its successor.
/// @param claimed Whether some pixel claims the claimant itself.
/// @param number The number of the claimant.
/// @return The key.
template <class Point>
LSFM_HOST_DEVICE inline unsigned long long key_of_claim(
    const EdgeView& view, const Point& from, const Point& to, bool claimed, int number) {
  const int turn = cyclic_difference(direction_of_step(to.x - from.x, to.y - from.y), view.direction(to.x, to.y));
  return claim_key(claimed, turn, view.magnitude(from.x, from.y), number);
}

/// @brief Whether an edge pixel is the first one of its chain while only neighbors are linked: no pixel claims it.
///
/// The CPU and the device fill both arrays alike, so the gap search asks both the same way.
struct FirstOfChain {
  const int* numbers = nullptr;            ///< @brief The number of every edge pixel, at its row-major index
  const unsigned char* claimed = nullptr;  ///< @brief Whether some pixel claims an edge pixel, at its number

  /// @brief Ask for an edge pixel.
  /// @param index Its row-major index.
  /// @return True when no pixel claims it.
  LSFM_HOST_DEVICE bool operator()(int index) const { return claimed[numbers[index]] == 0; }
};

/// @brief The pixel behind a gap that the last pixel of a chain claims.
struct GapTarget {
  int index = -1;       ///< @brief Its row-major index, or -1 for none
  int steps = 0;        ///< @brief The missing pixels between the two
  bool turned = false;  ///< @brief Whether the step out of the gap turns
};

/// @brief Look for the chain that goes on behind a gap, for an edge pixel that no neighbor can follow.
///
/// The search steps on in the pixel's direction. After each step it looks at the pixel straight ahead, then at the one
/// a turn towards the next higher direction and at the one a turn towards the next lower one. The first of them that
/// has the pixel's very direction and begins a chain is the target. The search ends without one where a step leads
/// outside the maps or onto an edge pixel, since what lies there is no gap, or after the allowed number of steps.
/// @param view The edges.
/// @param x The column of the edge pixel.
/// @param y The row of the edge pixel.
/// @param max_gap The most missing pixels.
/// @param is_first Which edge pixels begin a chain.
/// @return The target.
LSFM_HOST_DEVICE inline GapTarget gap_target(
    const EdgeView& view, int x, int y, int max_gap, const FirstOfChain& is_first) {
  const int direction = view.direction(x, y);
  for (int steps = 1; steps <= max_gap; ++steps) {
    x += step_x(direction);
    y += step_y(direction);
    if (!view.inside(x, y) || view.direction(x, y) >= 0) break;
    const int turns[3] = {0, 1, 7};
    for (const int turn : turns) {
      const int ahead_x = x + step_x(direction + turn);
      const int ahead_y = y + step_y(direction + turn);
      if (!view.inside(ahead_x, ahead_y) || view.direction(ahead_x, ahead_y) != direction) continue;
      const int index = ahead_y * view.cols + ahead_x;
      if (is_first(index)) return GapTarget{index, steps, turn != 0};
    }
  }
  return GapTarget{};
}

/// @brief What decides which of the pixels that claim the same pixel over a gap is kept as the one before it.
///
/// The claimant with the greatest key is kept: the one with the shortest gap, then one that goes straight on, then the
/// first one.
/// @param target What `gap_target` gives for the claimant, not none; its gap is below 2^15 pixels.
/// @param number The number of the claimant among the edge pixels in row-major order, below 2^30.
/// @return The key, never 0 and different for every claimant; `claimant_of` gives the number back.
LSFM_HOST_DEVICE inline unsigned long long gap_key(const GapTarget& target, int number) {
  return static_cast<unsigned long long>((1 << 15) - target.steps) << 31 | (target.turned ? 0ULL : 1ULL) << 30 |
         static_cast<unsigned long long>((1 << 30) - 1 - number);
}

/// @brief Whether an inner point of a linked chain is a corner whose two neighbors in the chain touch each other.
/// @tparam Point A type with members `x` and `y`.
/// @param before The point before it.
/// @param point The point.
/// @param behind The point after it.
/// @return True when the chain stays connected without the point.
template <class Point>
LSFM_HOST_DEVICE inline bool is_corner(const Point& before, const Point& point, const Point& behind) {
  const int dx = behind.x - before.x;
  const int dy = behind.y - before.y;
  const bool diagonal = (dx == 1 || dx == -1) && (dy == 1 || dy == -1);
  return diagonal && (point.x == before.x || point.y == before.y) && (point.x == behind.x || point.y == behind.y);
}

/// @brief Whether a corner stays in its chain.
///
/// Of a run of corners every second one goes, the first one included. The points that stay touch each other, and on a
/// diagonal edge two pixels wide they are the pixels of one of its sides.
/// @param corner The position of the corner in its chain.
/// @param last_other The position of the last point before it that is no corner; the first point of a chain is none.
/// @return True when it stays.
LSFM_HOST_DEVICE inline bool keeps_corner(int corner, int last_other) { return (corner - last_other) % 2 == 0; }

/// @brief Whether a chain is long enough and strong enough to be kept.
/// @param pixels The number of its pixels without the corners that go.
/// @param max_magnitude The largest squared magnitude of its pixels, those corners included.
/// @param min_pixels The fewest pixels of a chain.
/// @param high The threshold one pixel has to exceed.
/// @return True for a kept chain.
LSFM_HOST_DEVICE inline bool is_kept_chain(int pixels, int max_magnitude, int min_pixels, int high) {
  return pixels >= min_pixels && max_magnitude > high;
}

// ----- Cutting at corners, as LsdCC::computeSeg does it with CC_CORNER_RULE -------------------------------

/// @brief The turns between the first of some steps of a chain and a later one.
/// @tparam Point A type with members `x` and `y`.
/// @param points The first of the points of the steps.
/// @param step The number of the later step, from 1 on; step 0 leads from the first point to the second.
/// @return 0 to 4, or -1 when one of the two steps leads over a gap.
template <class Point>
LSFM_HOST_DEVICE inline int turn_to_step(const Point* points, int step) {
  const int ax = points[1].x - points[0].x;
  const int ay = points[1].y - points[0].y;
  const int bx = points[step + 1].x - points[step].x;
  const int by = points[step + 1].y - points[step].y;
  const bool neighbors = ax >= -1 && ax <= 1 && ay >= -1 && ay <= 1 && bx >= -1 && bx <= 1 && by >= -1 && by <= 1;
  return neighbors ? cyclic_difference(direction_of_step(ax, ay), direction_of_step(bx, by)) : -1;
}

/// @brief Where a chain is cut because it turns sharply at one of its points.
///
/// The rule compares the step before the last one to the point with the step to the point and with the one or two steps
/// after it. The chain is cut before the point when the first of these steps and the next one both differ from it by
/// more than one turn; when the next one and the one after it do; and when the step to the point differs by two turns
/// and the second step after it goes the same way. Where the two steps after the point both differ by more than two
/// turns, the point still belongs to the chain before the corner, and the cut is behind it. A step over a gap takes
/// part in no comparison.
/// @tparam Point A type with members `x` and `y`.
/// @param points The points the chain indexes, their surplus corners removed.
/// @param begin The first point of the chain.
/// @param end The index behind the last point of the chain.
/// @param point The point.
/// @return The point before which the chain is cut, `point` or the one after it, or -1 for no cut.
template <class Point>
LSFM_HOST_DEVICE inline int corner_cut(const Point* points, int begin, int end, int point) {
  if (point < begin + 2 || point + 1 >= end) return -1;
  const Point* const steps = points + point - 2;
  const int here = turn_to_step(steps, 1);
  const int next = turn_to_step(steps, 2);
  if (here > 1 && next > 1) return point;
  if (point + 2 >= end) return -1;
  const int after = turn_to_step(steps, 3);
  if (next > 1 && after > 1) return next > 2 && after > 2 ? point + 1 : point;
  const bool same_way =
      steps[2].x - steps[1].x == steps[4].x - steps[3].x && steps[2].y - steps[1].y == steps[4].y - steps[3].y;
  return here == 2 && same_way ? point : -1;
}

/// @brief What `corner_cut` and the chains say about a point.
enum PieceMark : int {
  kInside = 0,      ///< @brief Neither of the two
  kCorner = 1,      ///< @brief `corner_cut` cuts the chain before the point
  kChainBegin = 2,  ///< @brief The point is the first one of a chain
};

/// @brief Whether a piece begins at a point.
///
/// Around one corner the rule can cut before several points in a row. Only the first of these cuts counts, so that no
/// piece of a single point is left between them.
/// @param marks The mark of every point.
/// @param point The point.
/// @return True for the first point of a chain and for the first one of a run of corner marks.
LSFM_HOST_DEVICE inline bool begins_piece(const int* marks, int point) {
  // The first point of a chain is no corner, so the point before a corner is one of the same chain.
  return marks[point] == kChainBegin || (marks[point] == kCorner && marks[point - 1] != kCorner);
}

// ----- Splitting, as LsdCC::splitSeg does it -------------------------------------------------------------------------

/// @brief What happens to a range of points before its distances are looked at.
enum class RangeAction : std::uint8_t {
  kDrop,     ///< @brief It has too few points
  kKeep,     ///< @brief It is a segment as it is
  kExamine,  ///< @brief It is split if a point lies too far from its chord
};

/// @brief What happens to a range of points of a size.
/// @param size The number of points.
/// @param min_pixels The fewest points of a segment.
/// @param error_distance The distance above which a range is split.
/// @return The action.
LSFM_HOST_DEVICE inline RangeAction range_action(int size, int min_pixels, float error_distance) {
  if (size < min_pixels) return RangeAction::kDrop;
  if (static_cast<float>(size) < mul(2.F, error_distance)) return RangeAction::kKeep;
  return RangeAction::kExamine;
}

/// @brief The distance of a point from the chord of a range, times the length of the chord.
/// @tparam Point A type with members `x` and `y`.
/// @param first The first point of the range.
/// @param last The last point of the range.
/// @param point The point.
/// @return The absolute dot product with the chord's normal; 64 bit, so no image size overflows it.
template <class Point>
LSFM_HOST_DEVICE inline long long chord_distance(const Point& first, const Point& last, const Point& point) {
  const long long nx = first.y - last.y;
  const long long ny = last.x - first.x;
  const long long distance = nx * (point.x - first.x) + ny * (point.y - first.y);
  return distance < 0 ? -distance : distance;
}

/// @brief The first of the inner points of a range that lies farthest from its chord.
/// @tparam Point A type with members `x` and `y`.
/// @param points The points the range indexes.
/// @param begin The first point of the range.
/// @param end The index behind the last point of the range.
/// @return Its index, or `begin` when no inner point is off the chord.
template <class Point>
LSFM_HOST_DEVICE inline int first_farthest(const Point* points, int begin, int end) {
  long long max_distance = 0;
  int farthest = begin;
  for (int i = begin + 1; i < end - 1; ++i) {
    const long long distance = chord_distance(points[begin], points[end - 1], points[i]);
    if (distance > max_distance) {
      max_distance = distance;
      farthest = i;
    }
  }
  return farthest;
}

/// @brief The polynomial of `cv::fastAtan2`, so that the corner check decides as `LsdCC`'s does.
/// @param y The y component.
/// @param x The x component.
/// @return The angle in degrees, 0 to 360.
LSFM_HOST_DEVICE inline float fast_atan2_degrees(float y, float x) {
  // OpenCV's constants, rounded to float in the same order.
  const float degrees = static_cast<float>(180.0 / 3.1415926535897932384626433832795);
  const float p1 = 0.9997878412794807F * degrees;
  const float p3 = -0.3258083974640975F * degrees;
  const float p5 = 0.1555786518463281F * degrees;
  const float p7 = -0.04432655554792128F * degrees;
  const float epsilon = 2.2204460492503131e-16F;  // DBL_EPSILON, which keeps atan2(0, 0) at 0

  const float ax = x < 0.F ? -x : x;
  const float ay = y < 0.F ? -y : y;
  const bool flat = ax >= ay;
  const float c = flat ? ay / add(ax, epsilon) : ax / add(ay, epsilon);
  const float c2 = mul(c, c);
  float angle = mul(add(mul(add(mul(add(mul(p7, c2), p5), c2), p3), c2), p1), c);
  if (!flat) angle = add(90.F, -angle);
  if (x < 0.F) angle = add(180.F, -angle);
  if (y < 0.F) angle = add(360.F, -angle);
  return angle;
}

/// @brief The direction from one point to another.
/// @tparam Point A type with members `x` and `y`.
/// @param from The point to start at.
/// @param to The point to end at.
/// @return The angle in degrees, as `fast_atan2_degrees` gives it.
template <class Point>
LSFM_HOST_DEVICE inline float heading(const Point& from, const Point& to) {
  return fast_atan2_degrees(static_cast<float>(to.y - from.y), static_cast<float>(to.x - from.x));
}

/// @brief Where a range is split: into [begin, left_end) and [right_begin, end).
struct Split {
  bool split = false;   ///< @brief False when the range is a segment as it is
  int left_end = 0;     ///< @brief The index behind the last point of the first part
  int right_begin = 0;  ///< @brief The index of the first point of the second part
};

/// @brief Decide whether and where to split a range that `range_action` says to examine.
///
/// The range is split at its farthest point. Where several points in a row are as far, the split stays at the first of
/// them near the start of the range, goes to the last of them near its end, and elsewhere depends on whether the
/// plateau runs along the chain or at a corner to it.
/// @tparam Point A type with members `x` and `y`.
/// @param points The points the range indexes.
/// @param begin The first point of the range.
/// @param end The index behind the last point of the range.
/// @param farthest What `first_farthest` gives for the range.
/// @param error_distance The distance above which the range is split.
/// @return The split; both parts may share a point.
template <class Point>
LSFM_HOST_DEVICE inline Split split_range(const Point* points, int begin, int end, int farthest, float error_distance) {
  const Point& first = points[begin];
  const Point& last = points[end - 1];
  const long long max_distance = chord_distance(first, last, points[farthest]);
  const long long dx = last.x - first.x;
  const long long dy = last.y - first.y;
  const double length = std::sqrt(static_cast<double>(dx * dx + dy * dy));
  if (!(static_cast<double>(max_distance) > mul(static_cast<double>(error_distance), length))) return Split{};

  // The points directly after the farthest one that are just as far.
  int plateau = 0;
  for (int i = farthest + 1; i < end - 1 && chord_distance(first, last, points[i]) == max_distance; ++i) ++plateau;

  int max_point = farthest;
  int max_end = farthest;
  if (plateau != 0) {
    max_end += plateau;
    if (begin + 3 > max_point) {
      max_end = max_point;
    } else if (max_end + 4 > end) {
      max_point = max_end;
    } else {
      // Compare the plateau's direction with the chain's before and behind it, modulo a half turn.
      const float middle = heading(points[max_point], points[max_end]);
      const float before = heading(points[max_point - 3], points[max_point - 1]);
      const float behind = heading(points[max_end + 1], points[max_end + 3]);
      const int turn_before = static_cast<int>(add(add(middle, -before), 360.F)) % 180;
      const int turn_behind = static_cast<int>(add(add(middle, -behind), 360.F)) % 180;

      if (turn_before < 45 && turn_behind < 45) {
        max_point += plateau / 2;
        max_end = max_point + plateau % 2;
      } else if (turn_before > turn_behind) {
        max_end = max_point + (plateau == 1 && turn_behind > 45 ? 1 : 0);
      } else {
        max_point = max_end - (plateau == 1 && turn_before > 45 ? 1 : 0);
      }
    }
  }
  return Split{true, max_point + 1, max_end};
}

// ----- Fitting -------------------------------------------------------------------------------------------------------

/// @brief The sums over the points of a range that a line is fitted from, exact in 64 bit.
struct FitSums {
  long long n = 0;   ///< @brief The number of points
  long long x = 0;   ///< @brief The sum of x
  long long y = 0;   ///< @brief The sum of y
  long long xx = 0;  ///< @brief The sum of x * x
  long long xy = 0;  ///< @brief The sum of x * y
  long long yy = 0;  ///< @brief The sum of y * y
};

/// @brief Add one point to the sums.
/// @param sums The sums.
/// @param x The column relative to the origin of the sums.
/// @param y The row relative to the origin of the sums.
LSFM_HOST_DEVICE inline void add_point(FitSums& sums, long long x, long long y) {
  ++sums.n;
  sums.x += x;
  sums.y += y;
  sums.xx += x * x;
  sums.xy += x * y;
  sums.yy += y * y;
}

/// @brief The sums over a range, from the running sums over all points before its begin and before its end.
/// @param before_begin The sums of absolute coordinates over the points before the range.
/// @param before_end The sums of absolute coordinates over the points before the end of the range.
/// @param origin_x The column the result is relative to.
/// @param origin_y The row the result is relative to.
/// @return What `add_point` gives for the points of the range; exact, since coordinates are below 2^15 and there are at
/// most 2^30 points.
LSFM_HOST_DEVICE inline FitSums sums_between(const FitSums& before_begin,
                                             const FitSums& before_end,
                                             long long origin_x,
                                             long long origin_y) {
  const long long n = before_end.n - before_begin.n;
  const long long x = before_end.x - before_begin.x;
  const long long y = before_end.y - before_begin.y;
  FitSums sums;
  sums.n = n;
  sums.x = x - n * origin_x;
  sums.y = y - n * origin_y;
  sums.xx = before_end.xx - before_begin.xx - 2 * origin_x * x + n * origin_x * origin_x;
  sums.xy = before_end.xy - before_begin.xy - origin_x * y - origin_y * x + n * origin_x * origin_y;
  sums.yy = before_end.yy - before_begin.yy - 2 * origin_y * y + n * origin_y * origin_y;
  return sums;
}

/// @brief A line by its unit normal and a point on it.
struct FittedLine {
  float nx = 0.F;  ///< @brief The x component of the normal
  float ny = 0.F;  ///< @brief The y component of the normal
  float cx = 0.F;  ///< @brief The x coordinate of the point
  float cy = 0.F;  ///< @brief The y coordinate of the point
};

/// @brief The total least squares line of the points of a range, with the normal as `EigenFit` chooses it.
///
/// Points that spread equally in every direction fit every line through their centroid equally well; they get the
/// horizontal one, whose normal is (0, 1), as `EigenFit` gives it.
/// @param sums The sums, relative to the origin; at least one point.
/// @param origin_x The column of the origin of the sums.
/// @param origin_y The row of the origin of the sums.
/// @return The line through the centroid.
LSFM_HOST_DEVICE inline FittedLine line_from_sums(const FitSums& sums, int origin_x, int origin_y) {
  const double n = static_cast<double>(sums.n);
  const double mean_x = static_cast<double>(sums.x) / n;
  const double mean_y = static_cast<double>(sums.y) / n;
  const double sx = add(static_cast<double>(sums.xx), -mul(static_cast<double>(sums.x), mean_x));
  const double sy = add(static_cast<double>(sums.yy), -mul(static_cast<double>(sums.y), mean_y));
  // EigenFit's covariance has the opposite sign.
  const double sxy = -add(static_cast<double>(sums.xy), -mul(static_cast<double>(sums.x), mean_y));

  const double difference = add(sx, -sy);
  const double root = std::sqrt(add(mul(difference, difference), mul(mul(4.0, sxy), sxy)));
  const double smallest = mul(0.5, add(add(sx, sy), -root));
  const double nx = sx > sy ? sxy : add(sy, -smallest);
  const double ny = sx > sy ? add(sx, -smallest) : sxy;
  const double norm = std::sqrt(add(mul(nx, nx), mul(ny, ny)));

  FittedLine line;
  line.nx = norm > 0.0 ? static_cast<float>(nx / norm) : 0.F;
  line.ny = norm > 0.0 ? static_cast<float>(ny / norm) : 1.F;
  line.cx = static_cast<float>(add(static_cast<double>(origin_x), mean_x));
  line.cy = static_cast<float>(add(static_cast<double>(origin_y), mean_y));
  return line;
}

}  // namespace detail
}  // namespace lsfm
