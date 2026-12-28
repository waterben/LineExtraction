//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file gradient_arrows.hpp
/// @brief Arrows along the mean gradient of square blocks of an image.

#pragma once

#include <opencv2/core.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace lsfm {

/// @brief One arrow per square block of pixels, along the block's mean gradient.
///
/// The image is cut into blocks of `cell` x `cell` pixels from its top left corner; a block cut by the right or lower
/// border has the pixels that are left. A block is kept if the mean of its magnitude is above the threshold and its
/// mean gradient is finite and not zero. Its arrow runs from center - v to center + v, so it points the way of the
/// gradient, from dark to bright. The center is that of the block's pixels, a pixel (x, y) being centered at (x, y). v
/// is the mean gradient divided by the largest mean-gradient length of all blocks (kept or not), or by its own length
/// without scaling, times cell / 2: no arrow is longer than a block is wide.
///
/// @param gx Horizontal gradient, one channel of int16, int32, float32 or float64.
/// @param gy Vertical gradient, of the size of gx and one of these types.
/// @param magnitude Gradient magnitude, of the size of gx and one of these types.
/// @param cell Width and height of a block in pixels, at least 1.
/// @param threshold A block is kept if its mean magnitude is above this.
/// @param scaled Length by the gradient's length; without it every arrow is as long as a block is wide.
/// @return CV_32F matrix with one row x1, y1, x2, y2 per arrow in pixel coordinates, row by row of blocks; no row for
/// an empty image or without a block kept.
/// @throws std::invalid_argument For another type or size, or a cell below 1.
inline cv::Mat gradient_arrows(
    const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& magnitude, int cell, double threshold, bool scaled) {
  const auto readable = [&gx](const cv::Mat& m) {
    return m.size() == gx.size() && m.channels() == 1 &&
           (m.depth() == CV_16S || m.depth() == CV_32S || m.depth() == CV_32F || m.depth() == CV_64F);
  };
  if (!readable(gx) || !readable(gy) || !readable(magnitude)) {
    throw std::invalid_argument(
        "gradient_arrows needs gx, gy and magnitude of one size and one channel of int16, int32, float32 or float64");
  }
  if (cell < 1) throw std::invalid_argument("gradient_arrows needs a cell of at least 1 pixel");

  /// A kept block: its center and mean gradient.
  struct Block {
    double x{0};
    double y{0};
    double gx{0};
    double gy{0};
  };
  std::vector<Block> blocks;
  double largest = 0;
  // no block is wider than the image, which keeps the steps over it from overflowing
  const int step = std::min(cell, std::max({gx.rows, gx.cols, 1}));
  std::array<cv::Mat, 3> strip;
  const std::array<const cv::Mat*, 3> images{&gx, &gy, &magnitude};
  for (int top = 0; top < gx.rows; top += step) {
    const cv::Range rows(top, std::min(top + step, gx.rows));
    // one row of blocks at a time in double, whatever the types are
    for (std::size_t i = 0; i < images.size(); ++i) images[i]->rowRange(rows).convertTo(strip[i], CV_64F);
    for (int left = 0; left < gx.cols; left += step) {
      const int right = std::min(left + step, gx.cols);
      std::array<double, 3> sum{};
      for (std::size_t i = 0; i < strip.size(); ++i) {
        for (int row = 0; row < rows.size(); ++row) {
          const double* values = strip[i].ptr<double>(row);
          for (int col = left; col < right; ++col) sum[i] += values[col];
        }
      }
      const double count = static_cast<double>(rows.size()) * (right - left);
      const double mean_gx = sum[0] / count;
      const double mean_gy = sum[1] / count;
      const double length = std::hypot(mean_gx, mean_gy);
      // one infinite value must not take the scale of all the other arrows
      if (!std::isfinite(length)) continue;
      largest = std::max(largest, length);
      if (sum[2] / count > threshold && length > 0) {
        blocks.push_back({(left + right - 1) / 2.0, (rows.start + rows.end - 1) / 2.0, mean_gx, mean_gy});
      }
    }
  }

  cv::Mat arrows(static_cast<int>(blocks.size()), 4, CV_32F);
  for (int i = 0; i < arrows.rows; ++i) {
    const Block& block = blocks[static_cast<std::size_t>(i)];
    const double half = cell / 2.0 / (scaled ? largest : std::hypot(block.gx, block.gy));
    float* arrow = arrows.ptr<float>(i);
    arrow[0] = static_cast<float>(block.x - block.gx * half);
    arrow[1] = static_cast<float>(block.y - block.gy * half);
    arrow[2] = static_cast<float>(block.x + block.gx * half);
    arrow[3] = static_cast<float>(block.y + block.gy * half);
  }
  return arrows;
}

}  // namespace lsfm
