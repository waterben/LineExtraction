//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file zc.hpp
/// @brief Zero-crossing edge detection methods.
/// Implements edge detection via zero-crossing detection in Laplacian or other
/// differential operators, supporting sub-pixel localization and hysteresis.

#pragma once

#include <edge/nms.hpp>

#include <cstdint>
#include <type_traits>

namespace lsfm {

// expected gradient direction are:
//           bright
//             ^ gy < 0->-pi/2
//             |
//     gx < 0  |  gx > 0->0
// bright <-- dark --> bright
//             |
//             |                             gradient direction of edge
//             v gy > 0->pi/2                              ^
//           bright                                        |
//                                                         |
// The gradient is orthogonal to the line direction  -------------> line direction
// line direction = gradiend direction + pi/2
// Since the positive y axis is from top to bottom, the positive rotation is clockwise
// For 8 region NMS we define following tags:
//
//  5   6   7
//   \  |  /
//    \ | /
//  4 --+-- 0
//    / | \
//   /  |  \
//  3   2   1
//
//
// The 4 region NMS only uses the positive part
//
//  1   2   3
//   \  |  /
//    \ | /
//  0 --+-- 0
//    / | \
//   /  |  \
//  3   2   1
//
// gradient to map ids:
//
//     -pi/8 to   pi/8 = 2 right
//      pi/8 to  3pi/8 = 3 right down
//     3pi/8 to  5pi/8 = 4 down
//     5pi/8 to  7pi/8 = 5 down left
//     7pi/8 to -7pi/8 = 6 left
//    -5pi/8 to -7pi/8 = 7 left up
//    -3pi/8 to -5pi/8 = 0 up
//     -pi/8 to -3pi/8 = 1 up right


typedef size_t index_type;
typedef std::vector<index_type> IndexVector;


template <class T>
inline bool eps_zero(T v) {
  // return std::abs(v) < 2;
  return v == 0;
}

inline bool eps_zero(float v) { return std::abs(v) < 0.001f; }

inline bool eps_zero(double v) { return std::abs(v) < 0.001; }

/// @brief No-op nearest crossing check (does nothing).
/// @tparam LT Laplacian element type
template <class LT>
struct NCC_NONE {
  /// @brief No-op test (never swaps indices).
  static inline void test(size_t& idx1, size_t& idx2, LT l1, LT l2) {
    static_cast<void>(idx1);
    static_cast<void>(idx2);
    static_cast<void>(l1);
    static_cast<void>(l2);
  }
};


/// @brief Basic nearest crossing check: selects the index closer to zero.
/// @tparam LT Laplacian element type
template <class LT>
struct NCC_BASIC {
  static inline void test(size_t& idx1, size_t& idx2, LT l1, LT l2) {
    if (std::abs(l1) > std::abs(l2)) std::swap(idx1, idx2);
  }
};


/// @brief 8-direction edge zero-crossing map.
/// Maps gradient orientations to one of 8 quantized directions for
/// zero-crossing detection.
/// @tparam LT Laplacian element type
/// @tparam DT Direction/gradient element type
template <class LT, class DT>
struct EZCMap8 {
  static constexpr int NUM_DIR = 8;
  static inline void map(char& dmap, DT xs, DT ys) {
    // we are within +-pi/8 at x
    if (std::abs(xs) > static_cast<DT>(0.923879533)) {
      dmap = (xs > 0 ? 2 : 6);
      // we are within +-pi/8 at y
    } else if (std::abs(ys) > static_cast<DT>(0.923879533)) {
      dmap = (ys > 0 ? 4 : 0);
    } else {
      if (xs > 0)
        dmap = (ys > 0 ? 3 : 1);
      else
        dmap = (ys > 0 ? 5 : 7);
    }
  }

  static inline void mapDiff(char& dmap, LT xs, LT ys) {
    if (xs == 0) {
      dmap = (ys > 0 ? 4 : 0);
      return;
    }

    if (ys == 0) {
      dmap = (xs > 0 ? 2 : 6);
      return;
    }

    DT d = std::abs(static_cast<DT>(ys) / static_cast<DT>(xs));

    if (d < 0.414) {
      dmap = (xs > 0 ? 2 : 6);
    } else if (d > 2.414) {
      dmap = (ys > 0 ? 4 : 0);
    } else {
      if (xs > 0)
        dmap = (ys > 0 ? 3 : 1);
      else
        dmap = (ys > 0 ? 5 : 7);
    }
  }

  /*static inline void process(const cv::Mat& l, LT low, LT high, IndexVector& seeds, cv::Mat &dmap) {
      FastZC8<LT,DT>::process(l,low,high,seeds,dmap);
  }*/

  static inline char type() { return '8'; }
};

/// @brief 4-direction edge zero-crossing map.
/// Maps gradient orientations to one of 4 quantized directions for
/// zero-crossing detection.
/// @tparam LT Laplacian element type
/// @tparam DT Direction/gradient element type
template <class LT, class DT>
struct EZCMap4 {
  static constexpr int NUM_DIR = 4;

  static inline void map(char& dmap, DT xs, DT ys) {
    // we are within +-pi/8 at x
    if (std::abs(xs) > static_cast<DT>(0.923879533)) {
      dmap = 2;
      // we are within +-pi/8 at y
    } else if (std::abs(ys) > static_cast<DT>(0.923879533)) {
      dmap = 0;
    } else {
      dmap = (xs * ys > 0 ? 3 : 1);
    }
  }

  static inline void mapDiff(char& dmap, LT xs, LT ys) {
    if (xs == 0) {
      dmap = 0;
      return;
    }

    if (ys == 0) {
      dmap = 2;
      return;
    }

    DT d = std::abs(static_cast<DT>(ys) / static_cast<DT>(xs));

    if (d < 0.414) {
      dmap = 2;
    } else if (d > 2.414) {
      dmap = 0;
    } else {
      // both are non-zero here, and their product may not fit their type
      dmap = ((xs > 0) == (ys > 0) ? 3 : 1);
    }
  }

  /*static inline void process(const cv::Mat& l, LT low, LT high, IndexVector& seeds, cv::Mat &dmap) {
      FastZC4<LT,DT>::process(l,low,high,seeds,dmap);
  }*/

  static inline char type() { return '4'; }
};

namespace detail {

/// @brief Type that holds the step between two values of a Laplacian.
///
/// The type itself for a floating-point one, `int` for an integral one of up to 16 bits, and `std::int64_t` for a
/// wider integral one.
///
/// @tparam LT Laplacian element type
template <class LT>
using zc_step_t =
    std::conditional_t<std::is_floating_point_v<LT>, LT, std::conditional_t<sizeof(LT) <= 2, int, std::int64_t>>;

/// @brief Size of the step between two values of a Laplacian.
///
/// @tparam LT Laplacian element type
/// @param a First value
/// @param b Second value
/// @return The absolute difference of the values
template <class LT>
inline zc_step_t<LT> zc_abs_difference(LT a, LT b) {
  return std::abs(static_cast<zc_step_t<LT>>(a) - static_cast<zc_step_t<LT>>(b));
}

/// @brief Step of a zero crossing between a pixel and its next neighbor in a row or a column.
///
/// The pixel and its neighbor differ in sign. Where one of them is zero, the values on both sides of that zero are not
/// zero and differ in sign: a response that only touches zero is no crossing, and two zeros in a row are none.
///
/// @tparam LT Laplacian element type
/// @param before Value in front of the pixel
/// @param here Value of the pixel
/// @param next Value of the neighbor
/// @param behind Value behind the neighbor
/// @return The pixel's value less the neighbor's one, or 0 without a crossing
template <class LT>
inline zc_step_t<LT> zc_difference(LT before, LT here, LT next, LT behind) {
  // the values whose signs have to differ: the pair itself, or the two around its zero
  const LT first = eps_zero(here) ? before : here;
  const LT last = !eps_zero(here) && eps_zero(next) ? behind : next;
  const bool crossing = neg_sign(here, next) && !eps_zero(first) && !eps_zero(last) && neg_sign(first, last);
  using Step = zc_step_t<LT>;
  return crossing ? static_cast<Step>(here) - static_cast<Step>(next) : Step{0};
}

/// @brief Index of the neighbor a normalized gradient points to.
///
/// @tparam FT Floating-point type
/// @param idx Linear index of the pixel
/// @param xs X component of the gradient, between -1 and 1
/// @param ys Y component of the gradient, between -1 and 1
/// @param cols Image width
/// @return Linear index of the neighbor, each component rounded to a step of -1, 0 or 1
template <class FT>
inline int zc_neighbor_index(int idx, FT xs, FT ys, int cols) {
  return idx + static_cast<int>(std::round(xs)) + static_cast<int>(std::round(ys)) * cols;
}

}  // namespace detail

/// @brief Find the zero crossings of a Laplacian without gradient information.
///
/// Each pixel is compared with its right and its lower neighbor, and the larger step of the two counts.
///
/// @tparam LT Laplacian element type
/// @tparam FT Floating-point type of the direction quantizer
/// @tparam NCC Nearest crossing check policy
/// @tparam EM Edge map direction quantizer
/// @param l Laplacian image
/// @param low Step a crossing has to exceed to be marked
/// @param high Step a crossing has to exceed to become a seed
/// @param seeds Output indices of the seed pixels
/// @param dmap Output direction map (CV_8S), negative where there is no edge
/// @param border Width of the border that is skipped
/// @note The neighbor reads need a border of at least 1 above and to the left, and 2 below and to the right; a
/// smaller border acts as that. A border that covers the image leaves every pixel of the direction map at -1,
/// with no seeds.
template <class LT, class FT, template <class> class NCC, template <class, class> class EM>
void zc_base(const cv::Mat& l, LT low, LT high, IndexVector& seeds, cv::Mat& dmap, int border = 2) {
  seeds.clear();
  const auto reserveCount = static_cast<IndexVector::size_type>(l.total() / 3);
  seeds.reserve(reserveCount);
  dmap.create(l.rows, l.cols, CV_8S);
  dmap.setTo(-1);
  const int border_start = detail::bounded_nms_border(border, l.rows, l.cols);
  const int border_end = std::max(border_start, 2);
  if (!detail::set_nms_border(dmap, border_start, border_end)) return;

  if (low > high) std::swap(high, low);

  const LT* pl = l.ptr<LT>();
  char* pdmap = dmap.template ptr<char>();

  size_t idx2, idxm;
  LT lp, lx, ly;
  using Step = detail::zc_step_t<LT>;
  Step xdiff, ydiff, mdiff;

  int last_row = l.rows - border_end, idx, r_end;
  for (int r = border_start; r != last_row; ++r) {
    idx = r * l.cols;
    r_end = idx + (l.cols - border_end);
    idx += border_start;

    for (; idx < r_end; ++idx) {
      if (pdmap[idx] != -1) continue;

      lp = pl[idx];
      lx = pl[idx + 1];
      ly = pl[idx + l.cols];


      xdiff = detail::zc_difference<LT>(pl[idx - 1], lp, lx, pl[idx + 2]);
      ydiff = detail::zc_difference<LT>(pl[idx - l.cols], lp, ly, pl[idx + 2 * l.cols]);

      idxm = static_cast<size_t>(idx) + 1;
      mdiff = std::abs(xdiff);
      if (std::abs(ydiff) > mdiff) {
        mdiff = std::abs(ydiff);
        idxm = static_cast<size_t>(idx) + static_cast<size_t>(l.cols);
        lx = ly;
      }

      if (mdiff > low) {
        idx2 = static_cast<size_t>(idx);
        NCC<LT>::test(idx2, idxm, lp, lx);
        EM<Step, FT>::mapDiff(pdmap[idx2], xdiff, ydiff);
        pdmap[idxm] = -2;
        if (mdiff > high) seeds.push_back(static_cast<IndexVector::value_type>(idx2));
      }
    }
  }
}

/// @brief Find the zero crossings of a Laplacian without gradient information, with thresholds per pixel.
///
/// Each pixel is compared with its right and its lower neighbor, and the larger step of the two counts.
///
/// @tparam LT Laplacian element type
/// @tparam FT Floating-point type of the direction quantizer
/// @tparam NCC Nearest crossing check policy
/// @tparam EM Edge map direction quantizer
/// @param l Laplacian image
/// @param low Image of the steps a crossing has to exceed to be marked
/// @param high Image of the steps a crossing has to exceed to become a seed
/// @param seeds Output indices of the seed pixels
/// @param dmap Output direction map (CV_8S), negative where there is no edge
/// @param border Width of the border that is skipped
/// @note The neighbor reads need a border of at least 1 above and to the left, and 2 below and to the right; a
/// smaller border acts as that. A border that covers the image leaves every pixel of the direction map at -1,
/// with no seeds.
template <class LT, class FT, template <class> class NCC, template <class, class> class EM>
void zc_base(
    const cv::Mat& l, const cv::Mat& low, const cv::Mat& high, IndexVector& seeds, cv::Mat& dmap, int border = 2) {
  seeds.clear();
  const auto reserveCount = static_cast<IndexVector::size_type>(l.total() / 3);
  seeds.reserve(reserveCount);
  dmap.create(l.rows, l.cols, CV_8S);
  dmap.setTo(-1);
  const int border_start = detail::bounded_nms_border(border, l.rows, l.cols);
  const int border_end = std::max(border_start, 2);
  if (!detail::set_nms_border(dmap, border_start, border_end)) return;

  const LT* pl = l.ptr<LT>();
  const LT* plow = low.ptr<LT>();
  const LT* phigh = high.ptr<LT>();
  char* pdmap = dmap.template ptr<char>();

  size_t idx2, idxm;
  LT lp, lx, ly;
  using Step = detail::zc_step_t<LT>;
  Step xdiff, ydiff, mdiff;

  int last_row = l.rows - border_end, idx, r_end;
  for (int r = border_start; r != last_row; ++r) {
    idx = r * l.cols;
    r_end = idx + (l.cols - border_end);
    idx += border_start;

    for (; idx < r_end; ++idx) {
      if (pdmap[idx] != -1) continue;

      lp = pl[idx];
      lx = pl[idx + 1];
      ly = pl[idx + l.cols];


      xdiff = detail::zc_difference<LT>(pl[idx - 1], lp, lx, pl[idx + 2]);
      ydiff = detail::zc_difference<LT>(pl[idx - l.cols], lp, ly, pl[idx + 2 * l.cols]);

      idxm = static_cast<size_t>(idx) + 1;
      mdiff = std::abs(xdiff);
      if (std::abs(ydiff) > mdiff) {
        mdiff = std::abs(ydiff);
        idxm = static_cast<size_t>(idx) + static_cast<size_t>(l.cols);
        lx = ly;
      }

      if (mdiff > plow[idx]) {
        idx2 = static_cast<size_t>(idx);
        NCC<LT>::test(idx2, idxm, lp, lx);
        EM<Step, FT>::mapDiff(pdmap[idx2], xdiff, ydiff);
        pdmap[idxm] = -2;
        if (mdiff > phigh[idx]) seeds.push_back(static_cast<IndexVector::value_type>(idx2));
      }
    }
  }
}

/// @brief Precise zero-crossing detection with sub-pixel interpolation.
/// Computes zero-crossings in the Laplacian using gradient-based direction
/// estimation and optional sub-pixel interpolation for refined edge positions.
/// @tparam GT Gradient element type
/// @tparam LT Laplacian element type
/// @tparam FT Floating-point type (default: float)
/// @tparam NCC Nearest crossing check policy (default: NCC_BASIC)
/// @tparam EM Edge map direction quantizer (default: EZCMap8)
/// @tparam Interpolate Interpolation method (default: LinearInterpolator)
/// @tparam P Polar coordinate converter (default: Polar)
/// @note The overloads with a gradient or a direction keep a border of at least what the interpolation reads:
/// `Interpolate::BorderStart + 1` above and to the left, `Interpolate::BorderEnd + 1` below and to the right. The
/// overloads without one keep at least 1 and 2. A smaller border acts as that minimum. A border that covers the
/// image leaves every pixel of the direction map at -1, with no seeds.
template <class GT,
          class LT,
          class FT = float,
          template <class> class NCC = NCC_BASIC,
          template <class, class> class EM = EZCMap8,
          template <class, class> class Interpolate = LinearInterpolator,
          template <class, class> class P = Polar>
struct PreciseZC {
  static constexpr int NUM_DIR = EM<LT, FT>::NUM_DIR;

  // compute zero crossing by given derivative maps and laplacian map
  static void process(const cv::Mat& gx,
                      const cv::Mat& gy,
                      const cv::Mat& l,
                      LT low,
                      LT high,
                      IndexVector& seeds,
                      cv::Mat& dmap,
                      int border = 2) {
    seeds.clear();
    const auto reserveCount = static_cast<IndexVector::size_type>(l.total() / 3);
    seeds.reserve(reserveCount);
    dmap.create(l.rows, l.cols, CV_8S);
    border = detail::bounded_nms_border(border, l.rows, l.cols);
    int borderStart = std::max(Interpolate<FT, LT>::BorderStart + 1, border),
        borderEnd = std::max(Interpolate<FT, LT>::BorderEnd + 1, border);
    if (!detail::set_nms_border(dmap, borderStart, borderEnd)) return;

    if (low > high) std::swap(high, low);

    const LT* pl = l.ptr<LT>();
    const GT* pgx = gx.ptr<GT>();
    const GT* pgy = gy.ptr<GT>();
    char* pdmap = dmap.template ptr<char>();

    int last_row = l.rows - borderEnd, idx, r_end;
    for (int r = borderStart; r != last_row; ++r) {
      idx = r * l.cols;
      r_end = idx + (l.cols - borderEnd);
      idx += borderStart;

      for (; idx < r_end; ++idx) {
        pdmap[idx] = -1;
        FT xs = pgx[idx];
        FT ys = pgy[idx];
        FT n = std::hypot(xs, ys);
        if (std::abs(n) < std::numeric_limits<FT>::epsilon()) continue;
        xs /= n;
        ys /= n;

        FT l1 = pl[idx];
        FT l2 = Interpolate<FT, LT>::getNB(l, static_cast<FT>(idx % l.cols) + xs, static_cast<FT>(idx / l.cols) + ys);

        if (neg_sign(l1, l2) && !eps_zero(l1) && !eps_zero(l2)) {
          FT diff = std::abs(l1 - l2);
          if (diff > low) {
            EM<LT, FT>::map(pdmap[idx], xs, ys);
            if (diff > high) seeds.push_back(static_cast<IndexVector::value_type>(idx));
          }
        }
      }
    }
  }

  // compute zero crossing by given derivative maps and laplacian map
  static void process(const cv::Mat& gx,
                      const cv::Mat& gy,
                      const cv::Mat& l,
                      const cv::Mat& low,
                      const cv::Mat& high,
                      IndexVector& seeds,
                      cv::Mat& dmap,
                      int border = 2) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(l.total() / 3));
    dmap.create(l.rows, l.cols, CV_8S);
    border = detail::bounded_nms_border(border, l.rows, l.cols);
    int borderStart = std::max(Interpolate<FT, LT>::BorderStart + 1, border),
        borderEnd = std::max(Interpolate<FT, LT>::BorderEnd + 1, border);
    if (!detail::set_nms_border(dmap, borderStart, borderEnd)) return;


    const LT* pl = l.ptr<LT>();
    const LT* plow = low.ptr<LT>();
    const LT* phigh = high.ptr<LT>();
    const GT* pgx = gx.ptr<GT>();
    const GT* pgy = gy.ptr<GT>();
    char* pdmap = dmap.template ptr<char>();

    int last_row = l.rows - borderEnd, idx, r_end;
    for (int r = borderStart; r != last_row; ++r) {
      idx = r * l.cols;
      r_end = idx + (l.cols - borderEnd);
      idx += borderStart;

      for (; idx < r_end; ++idx) {
        pdmap[idx] = -1;
        FT xs = pgx[idx];
        FT ys = pgy[idx];
        FT n = std::hypot(xs, ys);
        if (std::abs(n) < std::numeric_limits<FT>::epsilon()) continue;
        xs /= n;
        ys /= n;

        FT l1 = pl[idx];
        FT l2 = Interpolate<FT, LT>::getNB(l, static_cast<FT>(idx % l.cols) + xs, static_cast<FT>(idx / l.cols) + ys);

        if (neg_sign(l1, l2) && !eps_zero(l1) && !eps_zero(l2)) {
          FT diff = std::abs(l1 - l2);
          if (diff > plow[idx]) {
            EM<LT, FT>::map(pdmap[idx], xs, ys);
            if (diff > phigh[idx]) seeds.push_back(static_cast<IndexVector::value_type>(idx));
          }
        }
      }
    }
  }

  // compute zero crossing by given derivative maps and laplacian map (normalized gradient)
  static void processN(const cv::Mat& gx,
                       const cv::Mat& gy,
                       const cv::Mat& l,
                       LT low,
                       LT high,
                       IndexVector& seeds,
                       cv::Mat& dmap,
                       int border = 2) {
    seeds.clear();
    const auto reserveCount = static_cast<IndexVector::size_type>(l.total() / 3);
    seeds.reserve(reserveCount);
    dmap.create(l.rows, l.cols, CV_8S);
    border = detail::bounded_nms_border(border, l.rows, l.cols);
    int borderStart = std::max(Interpolate<FT, LT>::BorderStart + 1, border),
        borderEnd = std::max(Interpolate<FT, LT>::BorderEnd + 1, border);
    if (!detail::set_nms_border(dmap, borderStart, borderEnd)) return;

    if (low > high) std::swap(high, low);

    const LT* pl = l.ptr<LT>();
    const FT* pgx = gx.ptr<FT>();
    const FT* pgy = gy.ptr<FT>();
    char* pdmap = dmap.template ptr<char>();

    int last_row = l.rows - borderEnd, idx, r_end;
    for (int r = borderStart; r != last_row; ++r) {
      idx = r * l.cols;
      r_end = idx + (l.cols - borderEnd);
      idx += borderStart;

      for (; idx < r_end; ++idx) {
        FT l1 = pl[idx];
        FT xs = pgx[idx];
        FT ys = pgy[idx];
        FT l2 = Interpolate<FT, LT>::getNB(l, static_cast<FT>(idx % l.cols) + xs, static_cast<FT>(idx / l.cols) + ys);
        pdmap[idx] = -1;

        if (neg_sign(l1, l2) && !eps_zero(l1) && !eps_zero(l2)) {
          FT diff = std::abs(l1 - l2);
          if (diff > low) {
            EM<LT, FT>::map(pdmap[idx], xs, ys);
            if (diff > high) seeds.push_back(static_cast<IndexVector::value_type>(idx));
          }
        }
      }
    }
  }

  // compute zero crossing by given derivative maps and laplacian map (normalized gradient)
  static void processN(const cv::Mat& gx,
                       const cv::Mat& gy,
                       const cv::Mat& l,
                       const cv::Mat& low,
                       const cv::Mat& high,
                       IndexVector& seeds,
                       cv::Mat& dmap,
                       int border = 2) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(l.total() / 3));
    dmap.create(l.rows, l.cols, CV_8S);
    border = detail::bounded_nms_border(border, l.rows, l.cols);
    int borderStart = std::max(Interpolate<FT, LT>::BorderStart + 1, border),
        borderEnd = std::max(Interpolate<FT, LT>::BorderEnd + 1, border);
    if (!detail::set_nms_border(dmap, borderStart, borderEnd)) return;

    const LT* pl = l.ptr<LT>();
    const LT* plow = low.ptr<LT>();
    const LT* phigh = high.ptr<LT>();
    const FT* pgx = gx.ptr<FT>();
    const FT* pgy = gy.ptr<FT>();
    char* pdmap = dmap.template ptr<char>();

    int last_row = l.rows - borderEnd, idx, r_end;
    for (int r = borderStart; r != last_row; ++r) {
      idx = r * l.cols;
      r_end = idx + (l.cols - borderEnd);
      idx += borderStart;

      for (; idx < r_end; ++idx) {
        FT l1 = pl[idx];
        FT xs = pgx[idx];
        FT ys = pgy[idx];
        FT l2 = Interpolate<FT, LT>::getNB(l, static_cast<FT>(idx % l.cols) + xs, static_cast<FT>(idx / l.cols) + ys);
        pdmap[idx] = -1;

        if (neg_sign(l1, l2) && !eps_zero(l1) && !eps_zero(l2)) {
          FT diff = std::abs(l1 - l2);
          if (diff > plow[idx]) {
            EM<LT, FT>::map(pdmap[idx], xs, ys);
            if (diff > phigh[idx]) seeds.push_back(static_cast<IndexVector::value_type>(idx));
          }
        }
      }
    }
  }

  // compute zero crossing by given direction map and laplacian map
  static void process(const cv::Mat& dir,
                      const cv::Mat& l,
                      LT low,
                      LT high,
                      FT r_low,
                      FT r_high,
                      IndexVector& seeds,
                      cv::Mat& dmap,
                      int border = 2) {
    static FT pi2 = static_cast<FT>(2 * CV_PI), epsilon = static_cast<FT>(0.01);
    FT r_size = r_high - r_low;
    cv::Mat dirf = dir, gxf, gyf;
    if (r_size > pi2 + epsilon || r_size < pi2 - epsilon) {
      dirf = dir * (pi2 / r_size);
    }

    P<FT, FT>::polar2Cart(dirf, gxf, gyf);
    processN(gxf, gyf, l, low, high, seeds, dmap, border);
  }

  // compute zero crossing by given direction map and laplacian map
  static void process(const cv::Mat& dir,
                      const cv::Mat& l,
                      const cv::Mat& low,
                      const cv::Mat& high,
                      FT r_low,
                      FT r_high,
                      IndexVector& seeds,
                      cv::Mat& dmap,
                      int border = 2) {
    static FT pi2 = static_cast<FT>(2 * CV_PI), epsilon = static_cast<FT>(0.01);
    FT r_size = r_high - r_low;
    cv::Mat dirf = dir, gxf, gyf;
    if (r_size > pi2 + epsilon || r_size < pi2 - epsilon) {
      dirf = dir * (pi2 / r_size);
    }

    P<FT, FT>::polar2Cart(dirf, gxf, gyf);
    processN(gxf, gyf, l, low, high, seeds, dmap, border);
  }

  static void process(const cv::Mat& l, LT low, LT high, IndexVector& seeds, cv::Mat& dmap, int border = 2) {
    zc_base<LT, FT, NCC, EM>(l, low, high, seeds, dmap, border);
  }

  static void process(
      const cv::Mat& l, const cv::Mat& low, const cv::Mat& high, IndexVector& seeds, cv::Mat& dmap, int border = 2) {
    zc_base<LT, FT, NCC, EM>(l, low, high, seeds, dmap, border);
  }

  static inline std::string name() { return std::string("PreciseZC") + EM<LT, FT>::type(); }
};

/// @brief Fast zero-crossing detection without sub-pixel interpolation.
/// Computes zero-crossings in the Laplacian using gradient-based direction
/// estimation with integer-precision edge positions.
/// @tparam GT Gradient element type
/// @tparam LT Laplacian element type
/// @tparam FT Floating-point type (default: float)
/// @tparam NCC Nearest crossing check policy (default: NCC_BASIC)
/// @tparam EM Edge map direction quantizer (default: EZCMap8)
/// @tparam P Polar coordinate converter (default: Polar)
/// @note A border below 1 acts as 1; the overloads without a gradient or a direction also keep at least 2 pixels
/// below and to the right. A border that covers the image leaves every pixel of the direction map at -1, with no
/// seeds.
template <class GT,
          class LT,
          class FT = float,
          template <class> class NCC = NCC_BASIC,
          template <class, class> class EM = EZCMap8,
          template <class, class> class P = Polar>
struct FastZC {
  static constexpr int NUM_DIR = EM<LT, FT>::NUM_DIR;

  // compute zero crossing by given derivative maps and laplacian map
  static void process(const cv::Mat& gx,
                      const cv::Mat& gy,
                      const cv::Mat& l,
                      LT low,
                      LT high,
                      IndexVector& seeds,
                      cv::Mat& dmap,
                      int border = 2) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(l.total() / 3));
    dmap.create(l.rows, l.cols, CV_8S);
    border = detail::bounded_nms_border(border, l.rows, l.cols);
    if (!detail::set_nms_border(dmap, border, border)) return;

    if (low > high) std::swap(high, low);

    const LT* pl = l.ptr<LT>();
    const GT* pgx = gx.ptr<GT>();
    const GT* pgy = gy.ptr<GT>();
    char* pdmap = dmap.template ptr<char>();

    int last_row = l.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * l.cols;
      r_end = idx + (l.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        pdmap[idx] = -1;

        FT xs = pgx[idx];
        FT ys = pgy[idx];
        FT n = std::hypot(xs, ys);
        if (std::abs(n) < std::numeric_limits<FT>::epsilon()) continue;
        xs /= n;
        ys /= n;

        LT l1 = pl[idx];
        LT l2 = pl[detail::zc_neighbor_index(idx, xs, ys, l.cols)];

        if (neg_sign(l1, l2) && !eps_zero(l1) && !eps_zero(l2)) {
          const auto diff = detail::zc_abs_difference(l1, l2);
          if (diff > low) {
            EM<LT, FT>::map(pdmap[idx], xs, ys);
            if (diff > high) seeds.push_back(static_cast<IndexVector::value_type>(idx));
          }
        }
      }
    }
  }

  // compute zero crossing by given derivative maps and laplacian map
  static void process(const cv::Mat& gx,
                      const cv::Mat& gy,
                      const cv::Mat& l,
                      const cv::Mat& low,
                      const cv::Mat& high,
                      IndexVector& seeds,
                      cv::Mat& dmap,
                      int border = 2) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(l.total() / 3));
    dmap.create(l.rows, l.cols, CV_8S);
    border = detail::bounded_nms_border(border, l.rows, l.cols);
    if (!detail::set_nms_border(dmap, border, border)) return;

    const LT* pl = l.ptr<LT>();
    const LT* plow = low.ptr<LT>();
    const LT* phigh = high.ptr<LT>();
    const GT* pgx = gx.ptr<GT>();
    const GT* pgy = gy.ptr<GT>();
    char* pdmap = dmap.template ptr<char>();

    int last_row = l.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * l.cols;
      r_end = idx + (l.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        pdmap[idx] = -1;

        FT xs = pgx[idx];
        FT ys = pgy[idx];
        FT n = std::hypot(xs, ys);
        if (std::abs(n) < std::numeric_limits<FT>::epsilon()) continue;
        xs /= n;
        ys /= n;

        LT l1 = pl[idx];
        LT l2 = pl[detail::zc_neighbor_index(idx, xs, ys, l.cols)];

        if (neg_sign(l1, l2) && !eps_zero(l1) && !eps_zero(l2)) {
          const auto diff = detail::zc_abs_difference(l1, l2);
          if (diff > plow[idx]) {
            EM<LT, FT>::map(pdmap[idx], xs, ys);
            if (diff > phigh[idx]) seeds.push_back(static_cast<IndexVector::value_type>(idx));
          }
        }
      }
    }
  }

  // compute zero crossing by given derivative maps and laplacian map (normalized gradient)
  static void processN(const cv::Mat& gx,
                       const cv::Mat& gy,
                       const cv::Mat& l,
                       LT low,
                       LT high,
                       IndexVector& seeds,
                       cv::Mat& dmap,
                       int border = 2) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(l.total() / 3));
    dmap.create(l.rows, l.cols, CV_8S);
    border = detail::bounded_nms_border(border, l.rows, l.cols);
    if (!detail::set_nms_border(dmap, border, border)) return;

    if (low > high) std::swap(high, low);

    const LT* pl = l.ptr<LT>();
    const FT* pgx = gx.ptr<FT>();
    const FT* pgy = gy.ptr<FT>();
    char* pdmap = dmap.template ptr<char>();

    int last_row = l.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * l.cols;
      r_end = idx + (l.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        pdmap[idx] = -1;

        FT xs = pgx[idx];
        FT ys = pgy[idx];

        LT l1 = pl[idx];
        LT l2 = pl[detail::zc_neighbor_index(idx, xs, ys, l.cols)];

        if (neg_sign(l1, l2) && !eps_zero(l1) && !eps_zero(l2)) {
          const auto diff = detail::zc_abs_difference(l1, l2);
          if (diff > low) {
            EM<LT, FT>::map(pdmap[idx], xs, ys);
            if (diff > high) seeds.push_back(static_cast<IndexVector::value_type>(idx));
          }
        }
      }
    }
  }

  // compute zero crossing by given derivative maps and laplacian map (normalized gradient)
  static void processN(const cv::Mat& gx,
                       const cv::Mat& gy,
                       const cv::Mat& l,
                       const cv::Mat& low,
                       const cv::Mat& high,
                       IndexVector& seeds,
                       cv::Mat& dmap,
                       int border = 2) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(l.total() / 3));
    dmap.create(l.rows, l.cols, CV_8S);
    border = detail::bounded_nms_border(border, l.rows, l.cols);
    if (!detail::set_nms_border(dmap, border, border)) return;

    const LT* pl = l.ptr<LT>();
    const LT* plow = low.ptr<LT>();
    const LT* phigh = high.ptr<LT>();
    const FT* pgx = gx.ptr<FT>();
    const FT* pgy = gy.ptr<FT>();
    char* pdmap = dmap.template ptr<char>();

    int last_row = l.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * l.cols;
      r_end = idx + (l.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        pdmap[idx] = -1;

        FT xs = pgx[idx];
        FT ys = pgy[idx];

        LT l1 = pl[idx];
        LT l2 = pl[detail::zc_neighbor_index(idx, xs, ys, l.cols)];

        if (neg_sign(l1, l2) && !eps_zero(l1) && !eps_zero(l2)) {
          const auto diff = detail::zc_abs_difference(l1, l2);
          if (diff > plow[idx]) {
            EM<LT, FT>::map(pdmap[idx], xs, ys);
            if (diff > phigh[idx]) seeds.push_back(static_cast<IndexVector::value_type>(idx));
          }
        }
      }
    }
  }

  // compute zero crossing by given direction map and laplacian map
  static void process(const cv::Mat& dir,
                      const cv::Mat& l,
                      LT low,
                      LT high,
                      FT r_low,
                      FT r_high,
                      IndexVector& seeds,
                      cv::Mat& dmap,
                      int border = 2) {
    static FT pi2 = static_cast<FT>(2 * CV_PI), epsilon = static_cast<FT>(0.01);
    FT r_size = r_high - r_low;
    cv::Mat dirf = dir, gxf, gyf;
    if (r_size > pi2 + epsilon || r_size < pi2 - epsilon) {
      dirf = dir * (pi2 / r_size);
    }

    P<FT, FT>::polar2Cart(dirf, gxf, gyf);
    processN(gxf, gyf, l, low, high, seeds, dmap, border);
  }

  // compute zero crossing by given direction map and laplacian map
  static void process(const cv::Mat& dir,
                      const cv::Mat& l,
                      const cv::Mat& low,
                      const cv::Mat& high,
                      FT r_low,
                      FT r_high,
                      IndexVector& seeds,
                      cv::Mat& dmap,
                      int border = 2) {
    static FT pi2 = static_cast<FT>(2 * CV_PI), epsilon = static_cast<FT>(0.01);
    FT r_size = r_high - r_low;
    cv::Mat dirf = dir, gxf, gyf;
    if (r_size > pi2 + epsilon || r_size < pi2 - epsilon) {
      dirf = dir * (pi2 / r_size);
    }

    P<FT, FT>::polar2Cart(dirf, gxf, gyf);
    processN(gxf, gyf, l, low, high, seeds, dmap, border);
  }

  static void process(const cv::Mat& l, LT low, LT high, IndexVector& seeds, cv::Mat& dmap, int border = 2) {
    zc_base<LT, FT, NCC, EM>(l, low, high, seeds, dmap, border);
  }

  static void process(
      const cv::Mat& l, const cv::Mat& low, const cv::Mat& high, IndexVector& seeds, cv::Mat& dmap, int border = 2) {
    zc_base<LT, FT, NCC, EM>(l, low, high, seeds, dmap, border);
  }

  static inline std::string name() { return std::string("FastZC") + EM<LT, FT>::type(); }
};


/// @brief High-level zero-crossing edge detector with hysteresis thresholding.
/// Wraps a ZC implementation (PreciseZC or FastZC) with threshold management,
/// direction map storage, and hysteresis support.
/// @tparam GT Gradient element type
/// @tparam LT Laplacian element type
/// @tparam DT Direction/floating-point type (default: float)
/// @tparam ZC Zero-crossing implementation (default: FastZC)
template <class GT, class LT, class DT = float, class ZC = FastZC<GT, LT, DT>>
class ZeroCrossing : public ValueManager {
  cv::Mat dmap_;       // direction map, storing direction 0-X for each value that is above lower
                       // threshold, else -1 (border values are set all to -1); be 4, 8
  IndexVector seeds_;  // indexes of values above higher treshold (border values not included)


  double th_low_, th_high_;
  int border_;

 public:
  typedef GT grad_type;
  typedef LT lapalce_type;
  typedef DT dir_type;
  static constexpr int NUM_DIR = ZC::NUM_DIR;

  ZeroCrossing(double low = 0.004, double high = 0.012, int border = 2)
      : dmap_(), seeds_(), th_low_(low), th_high_(high), border_(border) {
    this->add("nms_th_low", std::bind(&ZeroCrossing<GT, LT, DT, ZC>::valueThresholdLow, this, std::placeholders::_1),
              "Lower threshold.");
    this->add("nms_th_high", std::bind(&ZeroCrossing<GT, LT, DT, ZC>::valueThresholdHigh, this, std::placeholders::_1),
              "Upper threshold.");
    this->add("nms_border", std::bind(&ZeroCrossing<GT, LT, DT, ZC>::valueBorder, this, std::placeholders::_1),
              "Border that is skipped for ZC.");
  }

  Value valueThresholdLow(const Value& t = Value::NAV()) {
    if (t.type()) thresholdLow(t.getDouble());
    return th_low_;
  }

  double thresholdLow() const { return th_low_; }

  void thresholdLow(double t) { th_low_ = t; }

  Value valueThresholdHigh(const Value& t = Value::NAV()) {
    if (t.type()) thresholdHigh(t.getDouble());
    return th_high_;
  }

  double thresholdHigh() const { return th_high_; }

  void thresholdHigh(double t) { th_high_ = t; }

  void threshold(double low, double high) {
    th_low_ = low;
    th_high_ = high;
  }

  Value valueBorder(const Value& b = Value::NAV()) {
    if (b.type()) border(b.getInt());
    return border_;
  }

  int border() const { return border_; }

  void border(int b) { border_ = b; }

  inline const cv::Mat& directionMap() const { return dmap_; }

  inline const IndexVector& seeds() const { return seeds_; }

  template <class LAPLACE, class QUAD>
  inline void processQ(LAPLACE& laplace, QUAD& quad) {
    LT low = laplace.laplaceThreshold(th_low_);
    LT high = laplace.laplaceThreshold(th_high_);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    process(quad.oddx(), quad.oddy(), laplace.laplace(), low, high);
  }

  template <class QUAD>
  inline void processQ(QUAD& quad) {
    LT low = quad.evenThreshold(th_low_);
    LT high = quad.evenThreshold(th_high_);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    process(quad.oddx(), quad.oddy(), quad.even(), low, high);
  }

  template <class QUAD>
  inline void processQD(QUAD& quad) {
    LT low = quad.evenThreshold(th_low_);
    LT high = quad.evenThreshold(th_high_);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    typename QUAD::DirectionRange dr = quad.directionRange();
    process(quad.direction(), quad.even(), low, high, dr.lower, dr.upper);
  }

  template <class LAPLACE, class GRAD>
  inline void processG(LAPLACE& laplace, GRAD& grad) {
    LT low = laplace.laplaceThreshold(th_low_);
    LT high = laplace.laplaceThreshold(th_high_);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    process(grad.gx(), grad.gy(), laplace.laplace(), low, high);
  }

  template <class LAPLACE, class GRAD>
  inline void processD(LAPLACE& laplace, GRAD& grad) {
    LT low = laplace.laplaceThreshold(th_low_);
    LT high = laplace.laplaceThreshold(th_high_);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    typename GRAD::DirectionRange dr = grad.directionRange();
    process(grad.direction(), laplace.laplace(), low, high, dr.lower, dr.upper);
  }

  template <class LAPLACE>
  inline void process(const cv::Mat& img) {
    LAPLACE laplace;
    laplace.process(img);
    process(laplace, th_low_, th_high_);
  }

  template <class LAPLACE>
  inline void process(LAPLACE& laplace) {
    LT low = laplace.laplaceThreshold(th_low_);
    LT high = laplace.laplaceThreshold(th_high_);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);


    process(laplace.laplace(), low, high);
  }

  template <class LAPLACE>
  inline void process(LAPLACE& laplace, const cv::Mat data) {
    LT low = laplace.laplaceThreshold(th_low_);
    LT high = laplace.laplaceThreshold(th_high_);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);


    process(data, low, high);
  }

  // compute non zero crossing by given derivative maps and laplacian map
  inline void process(const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& l, LT low, LT high) {
    ZC::process(gx.isContinuous() ? gx : gx.clone(), gy.isContinuous() ? gy : gy.clone(),
                l.isContinuous() ? l : l.clone(), low, high, seeds_, dmap_, border_);
  }

  // compute non zero crossing by given direction map and laplacian map
  inline void process(const cv::Mat& dir, const cv::Mat& l, LT low, LT high, DT r_low, DT r_high) {
    ZC::process(dir.isContinuous() ? dir : dir.clone(), l.isContinuous() ? l : l.clone(), low, high, r_low, r_high,
                seeds_, dmap_, border_);
  }

  // compute non zero crossing laplacian map
  inline void process(const cv::Mat& l, LT low, LT high) {
    ZC::process(l.isContinuous() ? l : l.clone(), low, high, seeds_, dmap_, border_);
  }

  // compute non zero crossing by given derivative maps and laplacian map
  inline void process(const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& l, const cv::Mat& low, const cv::Mat& high) {
    ZC::process(gx.isContinuous() ? gx : gx.clone(), gy.isContinuous() ? gy : gy.clone(),
                l.isContinuous() ? l : l.clone(), low.isContinuous() ? low : low.clone(),
                high.isContinuous() ? high : high.clone(), seeds_, dmap_, border_);
  }

  // compute non zero crossing by given direction map and laplacian map
  inline void process(
      const cv::Mat& dir, const cv::Mat& l, const cv::Mat& low, const cv::Mat& high, DT r_low, DT r_high) {
    ZC::process(dir.isContinuous() ? dir : dir.clone(), l.isContinuous() ? l : l.clone(),
                low.isContinuous() ? low : low.clone(), high.isContinuous() ? high : high.clone(), r_low, r_high,
                seeds_, dmap_, border_);
  }

  // compute non zero crossing laplacian map
  inline void process(const cv::Mat& l, const cv::Mat& low, const cv::Mat& high) {
    ZC::process(l.isContinuous() ? l : l.clone(), low.isContinuous() ? low : low.clone(),
                high.isContinuous() ? high : high.clone(), seeds_, dmap_, border_);
  }

  /// @brief Compute hysteresis thresholding on edge map.
  /// @return Thresholded edge map
  cv::Mat hysteresis() const { return lsfm::hysteresis(dmap_, seeds_); }

  /// @brief Compute binary hysteresis thresholding on edge map.
  /// @param val Value to assign to edge pixels (default: 255)
  /// @return Binary edge map
  cv::Mat hysteresisBinary(uchar val = 255) const { return lsfm::hysteresis_binary(dmap_, seeds_, val); }

  /// @brief Get all edge pixels after hysteresis thresholding.
  /// @return Vector of edge pixel indices
  IndexVector hysteresis_edgels() const {
    IndexVector edgels = seeds_;
    lsfm::hysteresis_edgels(dmap_, edgels);
    return edgels;
  }

  /// @brief Get the name of this zero-crossing operator.
  /// @return Name string
  inline std::string name() const { return ZC::name(); }
};
}  // namespace lsfm
