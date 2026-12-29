//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file direction_display.hpp
/// @brief The gradient direction mapped to 8 bit, without computing the direction first.

#pragma once

#include <opencv2/core.hpp>
#include <opencv2/core/hal/intrin.hpp>
#include <opencv2/core/utility.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

// GCC and Clang can build one function for AVX2 in a program for any x86 processor
#if defined(__GNUC__) && (defined(__x86_64__) || defined(__i386__))
#  define LSFM_DIRECTION_AVX2 1
#  include <immintrin.h>
#endif

namespace lsfm {

namespace detail {

/// @brief atan2 of two integers that are given as floats, by a polynomial.
///
/// Abramowitz and Stegun 4.4.49, whose error is below 2e-8 radians; computed in single precision the result is within
/// 2e-6 radians of std::atan2 in double precision. Where both are 0 it is 0, as for std::atan2.
/// @param y The second argument's numerator, an integer value of at most 2^15 in magnitude.
/// @param x The denominator, as y.
/// @return The angle in radians, from -pi to pi.
inline float polynomial_atan2(float y, float x) {
  const float ax = std::abs(x);
  const float ay = std::abs(y);
  const float small = ax < ay ? ax : ay;
  const float large = ax < ay ? ay : ax;
  // a divisor of 1 where both are 0
  const float z = small / (large + static_cast<float>(large == 0.0F));
  const float s = z * z;
  float p = 0.0028662257F;
  p = p * s - 0.0161657367F;
  p = p * s + 0.0429096138F;
  p = p * s - 0.0752896400F;
  p = p * s + 0.1065626393F;
  p = p * s - 0.1420889944F;
  p = p * s + 0.1999355085F;
  p = p * s - 0.3333314528F;
  float angle = z + z * s * p;
  constexpr float pi = static_cast<float>(CV_PI);
  angle = ay > ax ? pi / 2 - angle : angle;
  angle = x < 0.0F ? pi - angle : angle;
  return y < 0.0F ? -angle : angle;
}

#ifdef LSFM_DIRECTION_AVX2
/// @brief The first pixels of polynomial_atan2_row, eight at a time, for a processor with AVX2.
///
/// The same operations in the same order as the other paths, without fused multiply-add, so the angles are the same
/// to the last bit.
/// @param gx Horizontal gradients of the row.
/// @param gy Vertical gradients of the row.
/// @param[out] angle The angles of the row, in radians.
/// @param cols The number of pixels in the row.
/// @param[in,out] low The lowest angle so far.
/// @param[in,out] high The highest angle so far.
/// @return The number of pixels done, a multiple of 8.
// Intrinsics, since the fixed-width vectors of OpenCV are built for the processor the whole program is built for
// NOLINTBEGIN(portability-simd-intrinsics)
__attribute__((target("avx2"))) inline int polynomial_atan2_avx2(
    const short* gx, const short* gy, float* angle, int cols, float& low, float& high) {
  const __m256 zero = _mm256_setzero_ps();
  const __m256 one = _mm256_set1_ps(1.0F);
  const __m256 sign = _mm256_set1_ps(-0.0F);
  const __m256 pi = _mm256_set1_ps(static_cast<float>(CV_PI));
  const __m256 half_pi = _mm256_set1_ps(static_cast<float>(CV_PI) / 2);
  const __m256 c1 = _mm256_set1_ps(-0.3333314528F);
  const __m256 c2 = _mm256_set1_ps(0.1999355085F);
  const __m256 c3 = _mm256_set1_ps(-0.1420889944F);
  const __m256 c4 = _mm256_set1_ps(0.1065626393F);
  const __m256 c5 = _mm256_set1_ps(-0.0752896400F);
  const __m256 c6 = _mm256_set1_ps(0.0429096138F);
  const __m256 c7 = _mm256_set1_ps(-0.0161657367F);
  const __m256 c8 = _mm256_set1_ps(0.0028662257F);
  __m256 lows = _mm256_set1_ps(low);
  __m256 highs = _mm256_set1_ps(high);
  int col = 0;
  for (; col + 8 <= cols; col += 8) {
    const __m256 x =
        _mm256_cvtepi32_ps(_mm256_cvtepi16_epi32(_mm_loadu_si128(reinterpret_cast<const __m128i*>(gx + col))));
    const __m256 y =
        _mm256_cvtepi32_ps(_mm256_cvtepi16_epi32(_mm_loadu_si128(reinterpret_cast<const __m128i*>(gy + col))));
    const __m256 ax = _mm256_andnot_ps(sign, x);
    const __m256 ay = _mm256_andnot_ps(sign, y);
    const __m256 large = _mm256_max_ps(ax, ay);
    const __m256 divisor = _mm256_add_ps(large, _mm256_and_ps(_mm256_cmp_ps(large, zero, _CMP_EQ_OQ), one));
    const __m256 z = _mm256_div_ps(_mm256_min_ps(ax, ay), divisor);
    const __m256 s = _mm256_mul_ps(z, z);
    __m256 p = c8;
    p = _mm256_add_ps(_mm256_mul_ps(p, s), c7);
    p = _mm256_add_ps(_mm256_mul_ps(p, s), c6);
    p = _mm256_add_ps(_mm256_mul_ps(p, s), c5);
    p = _mm256_add_ps(_mm256_mul_ps(p, s), c4);
    p = _mm256_add_ps(_mm256_mul_ps(p, s), c3);
    p = _mm256_add_ps(_mm256_mul_ps(p, s), c2);
    p = _mm256_add_ps(_mm256_mul_ps(p, s), c1);
    __m256 turn = _mm256_add_ps(z, _mm256_mul_ps(_mm256_mul_ps(z, s), p));
    turn = _mm256_blendv_ps(turn, _mm256_sub_ps(half_pi, turn), _mm256_cmp_ps(ay, ax, _CMP_GT_OQ));
    turn = _mm256_blendv_ps(turn, _mm256_sub_ps(pi, turn), _mm256_cmp_ps(x, zero, _CMP_LT_OQ));
    turn = _mm256_blendv_ps(turn, _mm256_sub_ps(zero, turn), _mm256_cmp_ps(y, zero, _CMP_LT_OQ));
    _mm256_storeu_ps(angle + col, turn);
    lows = _mm256_min_ps(lows, turn);
    highs = _mm256_max_ps(highs, turn);
  }
  alignas(32) float found[8];
  _mm256_store_ps(found, lows);
  low = *std::min_element(found, found + 8);
  _mm256_store_ps(found, highs);
  high = *std::max_element(found, found + 8);
  return col;
}
// NOLINTEND(portability-simd-intrinsics)
#endif

/// @brief polynomial_atan2 of the gradients of a row, several at a time where the processor can.
///
/// The compiler does not vectorize the loop by itself, and it is the larger part of the work.
/// @param gx Horizontal gradients of the row.
/// @param gy Vertical gradients of the row.
/// @param[out] angle The angles of the row, in radians.
/// @param cols The number of pixels in the row, at least 1.
/// @return The lowest and the highest angle of the row.
inline std::pair<float, float> polynomial_atan2_row(const short* gx, const short* gy, float* angle, int cols) {
  float low = std::numeric_limits<float>::max();
  float high = std::numeric_limits<float>::lowest();
  int col = 0;
#ifdef LSFM_DIRECTION_AVX2
  // false where cv::setUseOptimized(false) is set, as for the other vector paths of OpenCV
  if (cv::checkHardwareSupport(CV_CPU_AVX2)) col = polynomial_atan2_avx2(gx, gy, angle, cols, low, high);
#endif
#if CV_SIMD128
  cv::v_float32x4 lows = cv::v_setall_f32(low);
  cv::v_float32x4 highs = cv::v_setall_f32(high);
  const cv::v_float32x4 zero = cv::v_setzero_f32();
  const cv::v_float32x4 one = cv::v_setall_f32(1.0F);
  const cv::v_float32x4 pi = cv::v_setall_f32(static_cast<float>(CV_PI));
  const cv::v_float32x4 half_pi = cv::v_setall_f32(static_cast<float>(CV_PI) / 2);
  const cv::v_float32x4 c1 = cv::v_setall_f32(-0.3333314528F);
  const cv::v_float32x4 c2 = cv::v_setall_f32(0.1999355085F);
  const cv::v_float32x4 c3 = cv::v_setall_f32(-0.1420889944F);
  const cv::v_float32x4 c4 = cv::v_setall_f32(0.1065626393F);
  const cv::v_float32x4 c5 = cv::v_setall_f32(-0.0752896400F);
  const cv::v_float32x4 c6 = cv::v_setall_f32(0.0429096138F);
  const cv::v_float32x4 c7 = cv::v_setall_f32(-0.0161657367F);
  const cv::v_float32x4 c8 = cv::v_setall_f32(0.0028662257F);
  for (; col + 4 <= cols; col += 4) {
    const cv::v_float32x4 x = cv::v_cvt_f32(cv::v_load_expand(gx + col));
    const cv::v_float32x4 y = cv::v_cvt_f32(cv::v_load_expand(gy + col));
    const cv::v_float32x4 ax = cv::v_abs(x);
    const cv::v_float32x4 ay = cv::v_abs(y);
    const cv::v_float32x4 large = cv::v_max(ax, ay);
    const cv::v_float32x4 divisor = cv::v_add(large, cv::v_select(cv::v_eq(large, zero), one, zero));
    const cv::v_float32x4 z = cv::v_div(cv::v_min(ax, ay), divisor);
    const cv::v_float32x4 s = cv::v_mul(z, z);
    cv::v_float32x4 p = c8;
    p = cv::v_add(cv::v_mul(p, s), c7);
    p = cv::v_add(cv::v_mul(p, s), c6);
    p = cv::v_add(cv::v_mul(p, s), c5);
    p = cv::v_add(cv::v_mul(p, s), c4);
    p = cv::v_add(cv::v_mul(p, s), c3);
    p = cv::v_add(cv::v_mul(p, s), c2);
    p = cv::v_add(cv::v_mul(p, s), c1);
    cv::v_float32x4 turn = cv::v_add(z, cv::v_mul(cv::v_mul(z, s), p));
    turn = cv::v_select(cv::v_gt(ay, ax), cv::v_sub(half_pi, turn), turn);
    turn = cv::v_select(cv::v_lt(x, zero), cv::v_sub(pi, turn), turn);
    turn = cv::v_select(cv::v_lt(y, zero), cv::v_sub(zero, turn), turn);
    cv::v_store(angle + col, turn);
    lows = cv::v_min(lows, turn);
    highs = cv::v_max(highs, turn);
  }
  low = std::min(low, cv::v_reduce_min(lows));
  high = std::max(high, cv::v_reduce_max(highs));
#endif
  for (; col < cols; ++col) {
    angle[col] = polynomial_atan2(static_cast<float>(gy[col]), static_cast<float>(gx[col]));
    low = std::min(low, angle[col]);
    high = std::max(high, angle[col]);
  }
  return {low, high};
}

/// @brief Whether any of 16 angles lies at or past one of two limits.
/// @param angle The first of the 16 angles.
/// @param below The lower limit.
/// @param above The upper limit.
/// @return True if one is at most below or at least above; always true where the processor has no vector unit.
inline bool any_outside(const float* angle, float below, float above) {
#if CV_SIMD128
  const cv::v_float32x4 lower = cv::v_setall_f32(below);
  const cv::v_float32x4 upper = cv::v_setall_f32(above);
  cv::v_float32x4 found = cv::v_setzero_f32();
  for (int i = 0; i < 16; i += 4) {
    const cv::v_float32x4 a = cv::v_load(angle + i);
    found = cv::v_or(found, cv::v_or(cv::v_le(a, lower), cv::v_ge(a, upper)));
  }
  return cv::v_check_any(found);
#else
  (void)angle;
  (void)below;
  (void)above;
  return true;
#endif
}

/// @brief Maps 16 angles to 8 bit in single precision, where that settles all of them.
/// @param angle The first of the 16 angles.
/// @param low The angle that becomes 0.
/// @param factor The levels per radian.
/// @param margin How far the single precision level may lie from the true one.
/// @param[out] value The 16 levels, written only where the result is true.
/// @return False if a level lies within margin of a step between two 8 bit values, or without a vector unit.
inline bool map_to_levels(const float* angle, float low, float factor, float margin, uchar* value) {
#if CV_SIMD128
  const cv::v_float32x4 lowest = cv::v_setall_f32(low);
  const cv::v_float32x4 scale = cv::v_setall_f32(factor);
  const cv::v_float32x4 next_to_step = cv::v_setall_f32(0.5F - margin);
  cv::v_float32x4 unsure = cv::v_setzero_f32();
  const auto round = [&](int i) {
    const cv::v_float32x4 level = cv::v_mul(cv::v_sub(cv::v_load(angle + i), lowest), scale);
    const cv::v_int32x4 nearest = cv::v_round(level);
    const cv::v_float32x4 away = cv::v_abs(cv::v_sub(level, cv::v_cvt_f32(nearest)));
    unsure = cv::v_or(unsure, cv::v_ge(away, next_to_step));
    return nearest;
  };
  const cv::v_int32x4 first = round(0);
  const cv::v_int32x4 second = round(4);
  const cv::v_int32x4 third = round(8);
  const cv::v_int32x4 fourth = round(12);
  if (cv::v_check_any(unsure)) return false;
  cv::v_store(value, cv::v_pack_u(cv::v_pack(first, second), cv::v_pack(third, fourth)));
  return true;
#else
  (void)angle;
  (void)low;
  (void)factor;
  (void)margin;
  (void)value;
  return false;
#endif
}

}  // namespace detail

/// @brief The direction of a gradient, atan2(gy, gx) in double precision, mapped linearly to 8 bit.
///
/// Gives what mapping the double direction image of lsfm::Direction gives, pixel by pixel and with the same range: the
/// lowest direction of the image becomes 0 and the highest 255, rounded to the nearest value with halves to even, and
/// an image with one direction only becomes all 0. It takes a fraction of the time, because a polynomial settles every
/// pixel but those whose value lies next to a step, where std::atan2 is asked, and because the rows are shared between
/// the threads of cv::parallel_for_.
///
/// @param gx Horizontal gradient, one channel of int16.
/// @param gy Vertical gradient, of the size of gx and int16.
/// @return The CV_8U image and the lowest and highest direction, in radians.
/// @throws std::invalid_argument For an empty image or another type or size.
inline std::tuple<cv::Mat, double, double> direction_to_display(const cv::Mat& gx, const cv::Mat& gy) {
  if (gx.empty() || gx.type() != CV_16SC1 || gy.type() != CV_16SC1 || gy.size() != gx.size()) {
    throw std::invalid_argument("direction_to_display needs gx and gy of one size and one channel of int16");
  }
  // how far the polynomial may lie from std::atan2, with room to spare
  constexpr double error = 4e-6;
  const int rows = gx.rows;
  const int cols = gx.cols;
  cv::Mat angles(gx.size(), CV_32F);
  std::vector<float> row_low(static_cast<std::size_t>(rows));
  std::vector<float> row_high(static_cast<std::size_t>(rows));
  const auto exact = [](short x, short y) { return std::atan2(static_cast<double>(y), static_cast<double>(x)); };

  cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
    for (int row = range.start; row < range.end; ++row) {
      const short* x = gx.ptr<short>(row);
      const short* y = gy.ptr<short>(row);
      float* angle = angles.ptr<float>(row);
      const auto [low, high] = detail::polynomial_atan2_row(x, y, angle, cols);
      row_low[static_cast<std::size_t>(row)] = low;
      row_high[static_cast<std::size_t>(row)] = high;
    }
  });
  const float near_low = *std::min_element(row_low.begin(), row_low.end());
  const float near_high = *std::max_element(row_high.begin(), row_high.end());

  // the exact ends of the range, from the pixels that can hold them
  std::vector<double> exact_low(static_cast<std::size_t>(rows), std::numeric_limits<double>::max());
  std::vector<double> exact_high(static_cast<std::size_t>(rows), std::numeric_limits<double>::lowest());
  cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
    const float below = near_low + static_cast<float>(2 * error);
    const float above = near_high - static_cast<float>(2 * error);
    for (int row = range.start; row < range.end; ++row) {
      const auto at = static_cast<std::size_t>(row);
      if (row_low[at] > below && row_high[at] < above) continue;
      const short* x = gx.ptr<short>(row);
      const short* y = gy.ptr<short>(row);
      const float* angle = angles.ptr<float>(row);
      // gradients repeat, so the last one asked is kept: a flat area would ask for it at every pixel
      short last_x = 0;
      short last_y = 0;
      double last = 0.0;
      for (int col = 0; col < cols;) {
        // most of a row is inside the range, 16 pixels at a time
        const int end = std::min(col + 16, cols);
        if (end - col == 16 && !detail::any_outside(angle + col, below, above)) {
          col = end;
          continue;
        }
        for (; col < end; ++col) {
          if (angle[col] > below && angle[col] < above) continue;
          if (x[col] != last_x || y[col] != last_y) {
            last_x = x[col];
            last_y = y[col];
            last = exact(last_x, last_y);
          }
          exact_low[at] = std::min(exact_low[at], last);
          exact_high[at] = std::max(exact_high[at], last);
        }
      }
    }
  });
  const double lowest = *std::min_element(exact_low.begin(), exact_low.end());
  const double highest = *std::max_element(exact_high.begin(), exact_high.end());
  const double factor = highest > lowest ? 255.0 / (highest - lowest) : 0.0;

  cv::Mat out(gx.size(), CV_8U);
  cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
    const double margin = error * factor;
    // in single precision the level is off by what rounding the lowest direction, the difference and the product add
    const float low = static_cast<float>(lowest);
    const float scale = static_cast<float>(factor);
    const float wide_margin = static_cast<float>((error + 1e-6) * factor + 1e-4);
    for (int row = range.start; row < range.end; ++row) {
      const short* x = gx.ptr<short>(row);
      const short* y = gy.ptr<short>(row);
      const float* angle = angles.ptr<float>(row);
      uchar* value = out.ptr<uchar>(row);
      for (int col = 0; col < cols;) {
        const int end = std::min(col + 16, cols);
        if (end - col == 16 && detail::map_to_levels(angle + col, low, scale, wide_margin, value + col)) {
          col = end;
          continue;
        }
        for (; col < end; ++col) {
          double level = (static_cast<double>(angle[col]) - lowest) * factor;
          // next to the step between two values, only std::atan2 tells on which side the pixel is
          if (std::abs(level - std::floor(level) - 0.5) <= margin) {
            level = (static_cast<double>(exact(x[col], y[col])) - lowest) * factor;
          }
          value[col] = cv::saturate_cast<uchar>(level);
        }
      }
    }
  });
  return {out, lowest, highest};
}

}  // namespace lsfm
