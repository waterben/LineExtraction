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
#include <vector>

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

/// @brief polynomial_atan2 of the gradients of a row, four at a time where the processor can.
///
/// The compiler does not vectorize the loop by itself, and it is the larger part of the work.
/// @param gx Horizontal gradients of the row.
/// @param gy Vertical gradients of the row.
/// @param[out] angle The angles of the row, in radians.
/// @param cols The number of pixels in the row.
inline void polynomial_atan2_row(const short* gx, const short* gy, float* angle, int cols) {
  int col = 0;
#if CV_SIMD128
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
  }
#endif
  for (; col < cols; ++col) {
    angle[col] = polynomial_atan2(static_cast<float>(gy[col]), static_cast<float>(gx[col]));
  }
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
      detail::polynomial_atan2_row(x, y, angle, cols);
      float low = angle[0];
      float high = angle[0];
      for (int col = 1; col < cols; ++col) {
        low = angle[col] < low ? angle[col] : low;
        high = angle[col] > high ? angle[col] : high;
      }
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
      for (int col = 0; col < cols; ++col) {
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
  });
  const double lowest = *std::min_element(exact_low.begin(), exact_low.end());
  const double highest = *std::max_element(exact_high.begin(), exact_high.end());
  const double factor = highest > lowest ? 255.0 / (highest - lowest) : 0.0;

  cv::Mat out(gx.size(), CV_8U);
  cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
    const double margin = error * factor;
    for (int row = range.start; row < range.end; ++row) {
      const short* x = gx.ptr<short>(row);
      const short* y = gy.ptr<short>(row);
      const float* angle = angles.ptr<float>(row);
      uchar* value = out.ptr<uchar>(row);
      for (int col = 0; col < cols; ++col) {
        double level = (static_cast<double>(angle[col]) - lowest) * factor;
        // next to the step between two values, only std::atan2 tells on which side the pixel is
        if (std::abs(level - std::floor(level) - 0.5) <= margin) {
          level = (static_cast<double>(exact(x[col], y[col])) - lowest) * factor;
        }
        value[col] = cv::saturate_cast<uchar>(level);
      }
    }
  });
  return {out, lowest, highest};
}

}  // namespace lsfm
