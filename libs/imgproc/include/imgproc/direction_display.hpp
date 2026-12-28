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
#include <opencv2/core/utility.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace lsfm {

namespace detail {

/// @brief atan2 of two integers that are given as floats, by a polynomial that a compiler can vectorize.
///
/// Abramowitz and Stegun 4.4.49, whose error is below 2e-8 radians; computed in single precision the result is within
/// 2e-6 radians of std::atan2 in double precision. Where both are 0 it is 0, as for std::atan2.
inline float polynomial_atan2(float y, float x) {
  const float ax = std::abs(x);
  const float ay = std::abs(y);
  const float small = ax < ay ? ax : ay;
  const float large = ax < ay ? ay : ax;
  // a divisor of 1 where both are 0, so that the loop has no branch around the division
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

}  // namespace detail

/// @brief The direction of a gradient, atan2(gy, gx) in double precision, mapped linearly to 8 bit.
///
/// Gives what mapping the double direction image of lsfm::Direction gives, pixel by pixel and with the same range: the
/// lowest direction of the image becomes 0 and the highest 255, rounded to the nearest value with halves to even, and an image with one
/// direction only becomes all 0. It takes a fraction of the time, because a polynomial settles every pixel but those
/// whose value lies next to a step, where std::atan2 is asked, and because the rows are shared between the threads of
/// cv::parallel_for_.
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
      for (int col = 0; col < cols; ++col) {
        angle[col] = detail::polynomial_atan2(static_cast<float>(y[col]), static_cast<float>(x[col]));
      }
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
