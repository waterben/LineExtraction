//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file gradient_arrows.hpp
/// @brief Arrows along the mean gradient, or the mean angle, of square blocks of an image.

#pragma once

#include <opencv2/core.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace lsfm {

namespace detail {

/// @brief What one block of pixels asks of its arrow: the vector it runs along and the level it is kept by.
struct ArrowVector {
  double x{0};
  double y{0};
  double level{0};
};

/// @brief Whether a matrix can be read as one of the images of an arrow function.
/// @param m The matrix.
/// @param size The size it has to have.
/// @return Whether it has that size and one channel of int16, int32, float32 or float64.
inline bool readable_for_arrows(const cv::Mat& m, const cv::Size& size) {
  return m.size() == size && m.channels() == 1 &&
         (m.depth() == CV_16S || m.depth() == CV_32S || m.depth() == CV_32F || m.depth() == CV_64F);
}

/// @brief The arrows of the blocks of N images of one size, see gradient_arrows().
/// @param vector_of Gives the ArrowVector of a block from the images' rows of the block, in double, and the block's
/// columns [left, right).
/// @tparam N Number of images.
/// @tparam VectorOf Type of @p vector_of.
/// @param images The N images, all of one size.
/// @param cell Side length of a block in pixels.
/// @param threshold Shortest vector that keeps a block.
/// @param scaled Whether the arrows' length follows the magnitude.
/// @return The arrows of the kept blocks.
template <std::size_t N, class VectorOf>
cv::Mat block_arrows(
    const std::array<const cv::Mat*, N>& images, int cell, double threshold, bool scaled, VectorOf vector_of) {
  /// A kept block: its center and vector.
  struct Block {
    double x{0};
    double y{0};
    double vx{0};
    double vy{0};
  };
  std::vector<Block> blocks;
  double largest = 0;
  const int height = images[0]->rows;
  const int width = images[0]->cols;
  // no block is wider than the image, which keeps the steps over it from overflowing
  const int step = std::min(cell, std::max({height, width, 1}));
  std::array<cv::Mat, N> strip;
  for (int top = 0; top < height; top += step) {
    const cv::Range rows(top, std::min(top + step, height));
    // one row of blocks at a time in double, whatever the types are
    for (std::size_t i = 0; i < N; ++i) images[i]->rowRange(rows).convertTo(strip[i], CV_64F);
    for (int left = 0; left < width; left += step) {
      const int right = std::min(left + step, width);
      const ArrowVector vector = vector_of(strip, left, right);
      const double length = std::hypot(vector.x, vector.y);
      // one infinite value must not take the scale of all the other arrows
      if (!std::isfinite(length)) continue;
      largest = std::max(largest, length);
      if (vector.level > threshold && length > 0) {
        blocks.push_back({(left + right - 1) / 2.0, (rows.start + rows.end - 1) / 2.0, vector.x, vector.y});
      }
    }
  }

  cv::Mat arrows(static_cast<int>(blocks.size()), 4, CV_32F);
  for (int i = 0; i < arrows.rows; ++i) {
    const Block& block = blocks[static_cast<std::size_t>(i)];
    const double half = cell / 2.0 / (scaled ? largest : std::hypot(block.vx, block.vy));
    float* arrow = arrows.ptr<float>(i);
    arrow[0] = static_cast<float>(block.x - block.vx * half);
    arrow[1] = static_cast<float>(block.y - block.vy * half);
    arrow[2] = static_cast<float>(block.x + block.vx * half);
    arrow[3] = static_cast<float>(block.y + block.vy * half);
  }
  return arrows;
}

}  // namespace detail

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
  if (!detail::readable_for_arrows(gx, gx.size()) || !detail::readable_for_arrows(gy, gx.size()) ||
      !detail::readable_for_arrows(magnitude, gx.size())) {
    throw std::invalid_argument(
        "gradient_arrows needs gx, gy and magnitude of one size and one channel of int16, int32, float32 or float64");
  }
  if (cell < 1) throw std::invalid_argument("gradient_arrows needs a cell of at least 1 pixel");

  const std::array<const cv::Mat*, 3> images{&gx, &gy, &magnitude};
  return detail::block_arrows(images, cell, threshold, scaled,
                              [](const std::array<cv::Mat, 3>& strip, int left, int right) {
                                std::array<double, 3> sum{};
                                for (std::size_t i = 0; i < strip.size(); ++i) {
                                  for (int row = 0; row < strip[i].rows; ++row) {
                                    const double* values = strip[i].ptr<double>(row);
                                    for (int col = left; col < right; ++col) sum[i] += values[col];
                                  }
                                }
                                const double count = static_cast<double>(strip[0].rows) * (right - left);
                                return detail::ArrowVector{sum[0] / count, sum[1] / count, sum[2] / count};
                              });
}

/// @brief One arrow per square block of pixels, along the block's mean angle, such as a phase.
///
/// The blocks, the arrows' places and their lengths are those of gradient_arrows(), with these differences. The angle
/// of a block is that of the sum of the unit vectors (cos a, sin a) of its pixels, each weighted by its weight, so
/// angles on both sides of a full turn do not cancel. The weight's mean takes the place of the magnitude: a block is
/// kept if it is above the threshold, and a scaled arrow's length is the mean weight divided by the largest mean
/// weight of all blocks. A block whose weighted angles cancel each other has no direction and no arrow. An angle of 0
/// points to the right, one of pi / 2 down, as pixel rows grow downwards.
///
/// @param angle Angle of each pixel in radians, one channel of float32 or float64.
/// @param weight Weight of each pixel, at least 0, of the size of angle, one channel of int16, int32, float32 or
/// float64.
/// @param cell Width and height of a block in pixels, at least 1.
/// @param threshold A block is kept if its mean weight is above this.
/// @param scaled Length by the block's mean weight; without it every arrow is as long as a block is wide.
/// @return CV_32F matrix with one row x1, y1, x2, y2 per arrow in pixel coordinates, row by row of blocks; no row for
/// an empty image or without a block kept.
/// @throws std::invalid_argument For another type or size, or a cell below 1.
inline cv::Mat angle_arrows(const cv::Mat& angle, const cv::Mat& weight, int cell, double threshold, bool scaled) {
  if (!detail::readable_for_arrows(angle, angle.size()) || (angle.depth() != CV_32F && angle.depth() != CV_64F) ||
      !detail::readable_for_arrows(weight, angle.size())) {
    throw std::invalid_argument(
        "angle_arrows needs an angle of one channel of float32 or float64 and a weight of its size and one channel of "
        "int16, int32, float32 or float64");
  }
  if (cell < 1) throw std::invalid_argument("angle_arrows needs a cell of at least 1 pixel");

  const std::array<const cv::Mat*, 2> images{&angle, &weight};
  return detail::block_arrows(images, cell, threshold, scaled,
                              [](const std::array<cv::Mat, 2>& strip, int left, int right) {
                                double x = 0;
                                double y = 0;
                                double total = 0;
                                for (int row = 0; row < strip[0].rows; ++row) {
                                  const double* angles = strip[0].ptr<double>(row);
                                  const double* weights = strip[1].ptr<double>(row);
                                  for (int col = left; col < right; ++col) {
                                    x += weights[col] * std::cos(angles[col]);
                                    y += weights[col] * std::sin(angles[col]);
                                    total += weights[col];
                                  }
                                }
                                const double count = static_cast<double>(strip[0].rows) * (right - left);
                                const double level = total / count;
                                const double sum = std::hypot(x, y);
                                // angles that cancel leave, by the rounding of float32 angles, a direction of no
                                // meaning
                                const double length = sum > 1e-6 * std::abs(total) ? level / sum : 0.0;
                                return detail::ArrowVector{x * length, y * length, level};
                              });
}


}  // namespace lsfm
