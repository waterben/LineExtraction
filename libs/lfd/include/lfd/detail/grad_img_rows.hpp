//*****************************************************************************************
/// \copyright (c) 2016-2026 Manuel Lange & Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file grad_img_rows.hpp
/// @brief The rows a gradient and image descriptor samples beside a line, and the values it makes from their sums.

#pragma once

#include <geometry/line.hpp>

#include <algorithm>
#include <cmath>

namespace lsfm {
namespace detail {

/// @brief The parts of `GchGradImgInterpolate` around the sampling: where the rows of a line lie, and the step from a
/// row's sums to its values.
///
/// The descriptor of `lib_lfd` and the CUDA path of `lib_gpu` share it, so the two differ only in who sums the rows. A
/// row starts at `first()`, or `across()` further for each row before it, and is walked in `steps()` steps of
/// `along()`; all of them by repeated addition, on which the last bit of a position depends.
/// @tparam FT Float type of the coordinates and the values
template <class FT>
class GradImgRows {
 public:
  /// @brief The sums of a row, and as many values: the positive and the negative part of the gradient's first
  /// component, both of its second, the image, and the squares of these five.
  static constexpr int kValuesPerRow = 10;

  /// @brief Lay the rows beside a line.
  /// @param line The line segment
  /// @param rows The number of rows, at least 1
  /// @param row_distance The distance of two rows in pixels
  /// @param offset The offset of the first row from the line, along the line's normal
  /// @param direction The direction from a row to the next: 1 along the normal, -1 against it
  /// @param line_step The distance of two samples of a row in pixels, more than 0
  GradImgRows(const LineSegment<FT>& line, int rows, unsigned int row_distance, FT offset, FT direction, FT line_step)
      : first_(), along_(line.direction()), across_() {
    // The length in whole pixels; a shorter line counts as one pixel long.
    unsigned int length = static_cast<unsigned int>(line.length());
    if (length < 1) length = 1;

    across_ = Vec2<FT>(-getY(along_), getX(along_));
    across_ *= static_cast<FT>(row_distance) * direction;
    along_ *= line_step;

    first_ = line.line2world(Vec2<FT>(-((static_cast<FT>(length) - 1) / 2), offset), line.centerPoint());
    steps_ = static_cast<int>(static_cast<FT>(length) / line_step);
    norm_ = static_cast<FT>(1.0 / (static_cast<double>(steps_) * rows));
  }

  /// @brief The first position of the first row.
  /// @return The position in the image
  [[nodiscard]] const Vec2<FT>& first() const { return first_; }

  /// @brief The way from a position to the next one of its row.
  /// @return The vector along the line
  [[nodiscard]] const Vec2<FT>& along() const { return along_; }

  /// @brief The way from the first position of a row to that of the next row.
  /// @return The vector across the line
  [[nodiscard]] const Vec2<FT>& across() const { return across_; }

  /// @brief The number of positions of a row.
  /// @return The number, 0 where the step is longer than the line's length in whole pixels
  [[nodiscard]] int steps() const { return steps_; }

  /// @brief The factor from a sum of `values` to its mean.
  /// @return One over the positions of all rows
  [[nodiscard]] FT norm() const { return norm_; }

  /// @brief Make a row's values from its sums.
  ///
  /// The values are the means of the five quantities over all rows' positions, then their deviations; those of the
  /// image count twice.
  /// @param sums The `kValuesPerRow` sums of the row
  /// @param[out] dst The `kValuesPerRow` values of the row
  void values(const FT* sums, FT* dst) const {
    for (int k = 0; k < 5; ++k) {
      const FT mean = sums[k] * norm_;
      // Rounding can put a variance just below 0; one that is not a number stays so.
      const FT deviation = std::sqrt(std::max(sums[k + 5] * norm_ - mean * mean, FT(0)));
      dst[k] = k == 4 ? mean * 2 : mean;
      dst[k + 5] = k == 4 ? deviation * 2 : deviation;
    }
  }

 private:
  Vec2<FT> first_{};   ///< @brief First position of the first row
  Vec2<FT> along_;     ///< @brief From a position to the next one of its row
  Vec2<FT> across_{};  ///< @brief From a row to the next
  int steps_ = 0;      ///< @brief Positions of a row
  FT norm_ = 0;        ///< @brief One over the positions of all rows
};

}  // namespace detail
}  // namespace lsfm
